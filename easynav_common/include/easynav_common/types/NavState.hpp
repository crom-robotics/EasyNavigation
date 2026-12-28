// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// \file
/// \brief The navigation state: a typed blackboard the parts of EasyNav share, by key.

#ifndef EASYNAV_COMMON__TYPES__NAVSTATE_HPP_
#define EASYNAV_COMMON__TYPES__NAVSTATE_HPP_

#include <cxxabi.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

#include "crom/crom.hpp"

namespace easynav
{

/// \brief The name of a C++ type as people write it.
inline std::string demangle(const char * name)
{
  int status = 0;
  char * text = abi::__cxa_demangle(name, nullptr, nullptr, &status);
  std::string out = (status == 0 && text != nullptr) ? text : name;
  std::free(text);
  return out;
}

/**
 * @class NavState
 * @brief The navigation state: values of any type, by key, shared by all the parts of
 * EasyNav in one process.
 *
 * A NavState object is a view of a state. view() makes another view of the same state for
 * a part (a node and one of its cycles): the views share the values, and each one keeps
 * still, until its begin_cycle(), the values it has read, so that a step works on one
 * coherent set whatever the other threads write meanwhile (what it sets itself, it sees at
 * once). A view is used by one thread.
 *
 * - A key has one type and one writer, the owner of the view that declared it (unless
 *   allow_any_writer() opened it). Anything else throws.
 * - Every key is declared (declare()) when the part that writes it configures, and so is
 *   every member of a group: while EasyNav runs no key is made and keys_version() stays,
 *   so a real-time step never makes one nor looks its keys up again. set() of a key nobody
 *   declared makes it (tests, tools); after seal() that is a mistake take_keys_made_late() tells.
 * - get() of a key nobody set throws: ask has() first.
 * - A value set is never changed afterwards: a new set() publishes a new one.
 *
 * Each key is a crom::Shared: reading never waits and never copies, and a writer in a
 * real-time step allocates nothing once its key is warm. Only finding a key for the first
 * time, and writing one, take a lock (a crom::Guarded: it inherits priority).
 */
class NavState
{
  // Holds a lock of the state for `f`. One that an exception inside an earlier hold left
  // poisoned (CROM D-168) is good as it was left: what each hold changes is a standard
  // container operation, which leaves it whole, or a value written again in full. So it is
  // recovered (CROM says so) and `f` runs again on it.
  template<typename G, typename F>
  static auto hold(G & guarded, F && f)
  {
    // with() and recover() take a callable of their own (an rvalue).
    try {
      return guarded.with([&f](auto & state) {return f(state);});
    } catch (const crom::Error & e) {
      if (e.status() != crom::Status::Poisoned) {throw;}
      return guarded.recover([&f](auto & state) {return f(state);});
    }
  }

public:
  /// @brief An empty state, and the view of nobody in particular.
  NavState()
  : state_(std::make_shared<State>())
  {
    register_basic_printers();
  }

  virtual ~NavState() = default;

  // A view is moved, never copied: its readers are its own.
  NavState(NavState &&) = default;
  NavState & operator=(NavState &&) = default;

  /// @brief Another view of this state, for `owner` (a node): what it sets is its own.
  [[nodiscard]] NavState view(const std::string & owner) const
  {
    return NavState(state_, owner);
  }

  /// @brief Who this view writes as.
  [[nodiscard]] const std::string & owner() const {return owner_;}

  /// @brief Says that the activities and chains of `component` use this state: a run of CROM
  /// shares its locks among those of every component that says so, and `crom check` knows
  /// who may hold them. Before the run; while it runs, nobody else reaches the state.
  void used_by(crom::Component & component) const {component.uses(state_->index);}

  /// @brief Forgets the values this view keeps still: the next get() of each key gives its
  /// latest value. At the start of every cycle of the part that owns the view. When the keys
  /// changed (its first cycle, a new configuration), it finds them all: a key found later,
  /// in the middle of a run, allocates nothing.
  void begin_cycle()
  {
    ++cycle_;
    if (const std::uint64_t version = keys_version(); version != synced_) {
      synced_ = version;
      find_all();
    }
  }

  /// @brief Makes this view ready to read the values of `keys` (its reader of each one that
  /// is declared), so that reading the first value of one allocates nothing: for who keeps a
  /// list of keys, when it looks them up.
  void prepare(const std::vector<std::string> & keys) const
  {
    for (const std::string & key : keys) {
      if (Entry * entry = find(key); entry != nullptr) {
        Seen & seen = seen_.at(key);
        if (seen.reader == nullptr) {seen.reader = entry->reader();}
      }
    }
  }

  /// @brief Lets every view set `key`, not only the first that does. For the few keys that
  /// are orders several parts give.
  void allow_any_writer(const std::string & key)
  {
    hold(state_->index, [&](Index & index) {index.open.push_back(key);});
  }

  /// @brief Whether this view may set `key`: nobody did yet, it is its writer, or it is open.
  [[nodiscard]] bool can_set(const std::string & key) const
  {
    const Entry * entry = find(key);
    return entry == nullptr || entry->writer == owner_ || open(key);
  }

  /// @brief Makes `key`, of type `T`, written by this view, with no value yet: when the part
  /// that writes it configures, never in a step. Nothing if this view declared it already.
  /// @throws std::runtime_error If the key has another type or another writer.
  template<typename T>
  void declare(const std::string & key)
  {
    (void)entry_to_write<T>(key);
  }

  /// @brief Says that every key is declared by now (true: the parts configured) or not yet
  /// (false: they configure again). A key made by set() while sealed is made late: see
  /// take_keys_made_late().
  void seal(bool sealed)
  {
    hold(
      state_->index, [&](Index & index) {
        index.sealed = sealed;
        index.late.clear();
      });
  }

  /// @brief The keys made since seal(true) that nobody declared, in order, once each: each
  /// one allocated where it was set, and made every reader look its keys up again.
  [[nodiscard]] std::vector<std::string> take_keys_made_late()
  {
    return hold(state_->index, [](Index & index) {return std::exchange(index.late, {});});
  }

  /// @brief Sets the value of `key`, by copy.
  /// @throws std::runtime_error If the key has another type or another writer.
  template<typename T>
  void set(const std::string & key, const T & value)
  {
    TypedEntry<T> & entry = entry_to_write<T>(key);
    entry.publish(
      [&](Slot<T> & slot) {
        slot.pointer.reset();
        if (slot.value) {
          *slot.value = value;
        } else {
          slot.value.emplace(value);
        }
      });
    wrote(key);
  }

  /// @brief Sets the value of `key` to the object `value` points to, without a copy.
  /// Whoever keeps the pointer must not change the object afterwards.
  /// @throws std::runtime_error If the key has another type or another writer.
  template<typename T>
  void set(const std::string & key, const std::shared_ptr<T> value)
  {
    TypedEntry<std::remove_const_t<T>> & entry = entry_to_write<std::remove_const_t<T>>(key);
    entry.publish([&](Slot<std::remove_const_t<T>> & slot) {slot.pointer = value;});
    wrote(key);
  }

  /// @brief The value of `key`: the same one until begin_cycle(), whoever sets it meanwhile.
  /// @throws std::runtime_error If nobody set the key, or its type is not `T`.
  template<typename T>
  const T & get(const std::string & key) const
  {
    return slot_of<T>(key, "get").get();
  }

  /// @brief A copy of the value of `key`.
  /// @throws std::runtime_error As get().
  template<typename T>
  T get_safe(const std::string & key) const
  {
    return get<T>(key);
  }

  /// @brief The value of `key`, to keep beyond the cycle: the object it was set to by
  /// pointer, or a copy of the value it was set to.
  /// @throws std::runtime_error As get().
  template<typename T>
  std::shared_ptr<const T> get_ptr(const std::string & key) const
  {
    const Slot<T> & slot = slot_of<T>(key, "get_ptr");
    return slot.pointer ? slot.pointer : std::make_shared<const T>(*slot.value);
  }

  /// @brief Whether somebody set `key`.
  [[nodiscard]] bool has(const std::string & key) const
  {
    const Entry * entry = find(key);
    return entry != nullptr && entry->set.load();
  }

  /// @brief How many times `key` was set: 0 if nobody did. Whoever remembers the number
  /// knows later whether the key changed, without reading its value.
  [[nodiscard]] std::uint64_t changes(const std::string & key) const
  {
    const Entry * entry = find(key);
    return entry != nullptr ? entry->sets.load() : 0;
  }

  /// @brief The keys of type `T`, sorted: declared, whether set or not yet (ask has()).
  template<typename T>
  [[nodiscard]] std::vector<std::string> keys_of() const
  {
    std::vector<std::string> keys = hold(
      state_->index,
      [&](Index & index) {
        std::vector<std::string> found;
        for (const auto & [key, entry] : index.entries) {
          if (entry->type == typeid(T).hash_code()) {found.push_back(key);}
        }
        return found;
      });
    std::sort(keys.begin(), keys.end());
    return keys;
  }

  /// @brief A number that changes when a key is made or a group changes, and only then
  /// (while EasyNav runs, never: see declare()): who keeps the keys of keys_of() or of a
  /// group looks them up again when it does, not in every cycle. Reading it takes no lock.
  [[nodiscard]] std::uint64_t keys_version() const {return state_->keys_version.load();}

  /// @brief Makes `group_key` the group of `keys`: get_group() gives their values together.
  void set_group(const std::string & group_key, const std::vector<std::string> & keys)
  {
    hold(state_->index, [&](Index & index) {index.groups[group_key] = keys;});
    keys_changed();
  }

  /// @brief Adds `key` to the group `group_key` (made if missing). Nothing if it is there:
  /// keys_version() changes only if the group did.
  void add_to_group(const std::string & group_key, const std::string & key)
  {
    const bool added = hold(
      state_->index,
      [&](Index & index) {
        auto & members = index.groups[group_key];
        if (std::find(members.begin(), members.end(), key) != members.end()) {
          return false;
        }
        members.push_back(key);
        return true;
      });
    if (added) {keys_changed();}
  }

  /// @brief Whether there is a group `group_key`.
  [[nodiscard]] bool has_group(const std::string & group_key) const
  {
    return hold(
      state_->index,
      [&](Index & index) {return index.groups.find(group_key) != index.groups.end();});
  }

  /// @brief The keys of the group `group_key`; none if there is no such group.
  [[nodiscard]] std::vector<std::string> get_group_keys(const std::string & group_key) const
  {
    return hold(
      state_->index,
      [&](Index & index) {
        const auto it = index.groups.find(group_key);
        return it == index.groups.end() ? std::vector<std::string>() : it->second;
      });
  }

  /// @brief The names of the groups there are, sorted.
  [[nodiscard]] std::vector<std::string> get_group_names() const
  {
    std::vector<std::string> names = hold(
      state_->index,
      [&](Index & index) {
        std::vector<std::string> found;
        found.reserve(index.groups.size());
        for (const auto & group : index.groups) {found.push_back(group.first);}
        return found;
      });
    std::sort(names.begin(), names.end());
    return names;
  }

  /// @brief The values of the keys of the group `group_key` that have one, in its order.
  /// @throws std::runtime_error If there is no such group, or as get() for one of its keys
  /// nobody declared or of another type.
  template<typename T>
  std::vector<std::shared_ptr<const T>> get_group(const std::string & group_key) const
  {
    if (!has_group(group_key)) {
      throw std::runtime_error("Group key not found in get_group: " + group_key);
    }
    std::vector<std::shared_ptr<const T>> values;
    for (const std::string & key : get_group_keys(group_key)) {
      // Declared, with no value yet: not there.
      const Entry * entry = find(key);
      if (entry != nullptr && !entry->set.load()) {continue;}
      values.push_back(get_ptr<T>(key));
    }
    return values;
  }

  /// @brief Says how values of type `T` are shown by debug_string().
  template<typename T>
  static void register_printer(std::function<std::string(const T &)> printer)
  {
    auto & registry = printer_registry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    registry.printers[typeid(T).hash_code()] = [printer](const void * value) {
        return printer(*static_cast<const T *>(value));
      };
  }

  /// @brief Every key and its value, one per line, sorted by key: with the printer of its
  /// type if there is one, its type otherwise. A group is a line too, as official EasyNav
  /// shows it: its name and the list of its keys.
  [[nodiscard]] std::string debug_string() const
  {
    std::vector<std::pair<std::string, std::vector<std::string>>> groups;
    std::vector<std::string> keys = hold(
      state_->index,
      [&](Index & index) {
        std::vector<std::string> found;
        found.reserve(index.entries.size());
        for (const auto & [key, entry] : index.entries) {
          if (entry->set.load()) {found.push_back(key);}
        }
        groups.assign(index.groups.begin(), index.groups.end());
        return found;
      });
    const auto printer_of = [](std::size_t type) {
        auto & registry = printer_registry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto it = registry.printers.find(type);
        return it != registry.printers.end() ? it->second : Printer();
      };
    // The lines, formatted outside the lock: a printer may be slow.
    std::vector<std::pair<std::string, std::string>> lines;
    lines.reserve(keys.size() + groups.size());
    for (const std::string & key : keys) {
      Seen & seen = seen_of(key);
      const Printer printer = printer_of(seen.entry->type);
      lines.emplace_back(
        key, printer ? printer(value_of(seen)) : "<" + seen.entry->type_name + ">");
    }
    const Printer list_printer = printer_of(typeid(std::vector<std::string>).hash_code());
    for (const auto & [name, members] : groups) {
      lines.emplace_back(name, list_printer ? list_printer(&members) : std::string("<group>"));
    }
    // A value before the group of its name.
    std::stable_sort(
      lines.begin(), lines.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});
    std::ostringstream out;
    for (const auto & [key, text] : lines) {
      out << key << " = " << text << "\n";
    }
    return out.str();
  }

  /// @brief The printers of the plain types: numbers, texts, lists of texts.
  static void register_basic_printers()
  {
    static std::once_flag once;
    std::call_once(
      once, [] {
        register_printer<int>([](const int & v) {return std::to_string(v);});
        register_printer<float>([](const float & v) {return std::to_string(v);});
        register_printer<double>([](const double & v) {return std::to_string(v);});
        register_printer<std::string>([](const std::string & v) {return v;});
        register_printer<bool>([](const bool & v) {return std::string(v ? "true" : "false");});
        register_printer<char>([](const char & v) {return std::string(1, v);});
        register_printer<std::vector<std::string>>(
          [](const std::vector<std::string> & v) {
            std::ostringstream out;
            out << v.size() << " [";
            for (std::size_t i = 0; i < v.size(); ++i) {
              out << (i > 0 ? ", " : "") << v[i];
            }
            out << "]";
            return out.str();
          });
      });
  }

private:
  // What a key holds: a value of its own, or an object somebody else made.
  template<typename T>
  struct Slot
  {
    std::optional<T> value;
    std::shared_ptr<const T> pointer;
    [[nodiscard]] const T & get() const {return pointer ? *pointer : *value;}
  };

  // What a view uses to read a key: its own reader of the crom::Shared of the key.
  struct Reader
  {
    virtual ~Reader() = default;
    // The latest value (a Slot<T>), taken now and kept until the next call.
    virtual const void * latest() = 0;
    // The value inside a Slot<T>.
    virtual const void * value(const void * slot) const = 0;
  };

  // A key: its type, its writer and the crom::Shared that holds its value.
  struct Entry
  {
    virtual ~Entry() = default;
    virtual std::unique_ptr<Reader> reader() = 0;
    std::size_t type {0};
    std::string type_name;
    std::string writer;
    std::atomic<bool> set {false};
    std::atomic<std::uint64_t> sets {0};
  };

  template<typename T>
  struct TypedReader : Reader
  {
    explicit TypedReader(crom::SharedReader<Slot<T>> reader)
    : reader(std::move(reader)) {}
    const void * latest() override {return reader.get();}
    const void * value(const void * slot) const override
    {
      const Slot<T> * typed = static_cast<const Slot<T> *>(slot);
      return &typed->get();
    }
    crom::SharedReader<Slot<T>> reader;
  };

  template<typename T>
  struct TypedEntry : Entry
  {
    explicit TypedEntry(const std::string & key)
    : shared("nav_state." + key), writer_of(lock_name(key), shared.writer()) {}

    // The name of a guarded state is made of letters, digits and "_".
    static std::string lock_name(const std::string & key)
    {
      std::string name = "nav_state_" + key;
      for (char & c : name) {
        if (std::isalnum(static_cast<unsigned char>(c)) == 0) {c = '_';}
      }
      return name;
    }

    std::unique_ptr<Reader> reader() override
    {
      // Readers are made one at a time: the core takes them in order.
      std::lock_guard<std::mutex> lock(making_reader);
      return std::make_unique<TypedReader<T>>(shared.reader());
    }

    // Fills the next value in place and makes it the latest. One writer at a time: the two
    // cycles of a node, or the parts that share an open key, may write from two threads.
    template<typename Fill>
    void publish(Fill && fill)
    {
      hold(writer_of, [&](crom::SharedWriter<Slot<T>> & writer) {writer.fill(fill);});
      ++sets;
      set.store(true);
    }

    crom::Shared<Slot<T>> shared;
    crom::Guarded<crom::SharedWriter<Slot<T>>> writer_of;
    std::mutex making_reader;
  };

  // The keys there are. Entries are never removed: a pointer to one is good for ever.
  struct Index
  {
    std::unordered_map<std::string, std::shared_ptr<Entry>> entries;
    std::unordered_map<std::string, std::vector<std::string>> groups;
    std::vector<std::string> open;  // Keys any view may set.
    bool sealed {false};  // See seal().
    std::vector<std::string> late;  // Made while sealed, not told yet.
  };

  // The most any lock of the navigation state is held: what `crom check` counts that a step
  // may wait for it. A longer hold is counted and said.
  static constexpr std::chrono::milliseconds kLongestHold {1};

  struct State
  {
    State() {index.max_hold(kLongestHold);}

    // A family (nav_state*): each key has a lock of its own, made when the key is.
    crom::Guarded<Index> index {"nav_state*", Index{}};
    std::atomic<std::uint64_t> keys_version {0};  // See keys_version().
  };

  // After the change, so that who sees the new number sees what changed.
  void keys_changed() {state_->keys_version.fetch_add(1);}

  // A key as this view has it: its entry, its reader, and the value it keeps this cycle.
  struct Seen
  {
    Entry * entry {nullptr};
    std::unique_ptr<Reader> reader;
    const void * slot {nullptr};
    std::uint64_t cycle {0};
  };

  NavState(std::shared_ptr<State> state, std::string owner)
  : state_(std::move(state)), owner_(std::move(owner)) {}

  // Every key there is, remembered by the view: one lock.
  void find_all()
  {
    std::vector<std::pair<std::string, Entry *>> all;
    hold(
      state_->index, [&](Index & index) {
        all.reserve(index.entries.size());
        for (const auto & [key, entry] : index.entries) {all.emplace_back(key, entry.get());}
      });
    for (auto & [key, entry] : all) {
      seen_[key].entry = entry;
    }
  }

  // The entry of `key`, if there is one. Found once under the lock, remembered by the view.
  Entry * find(const std::string & key) const
  {
    const auto known = seen_.find(key);
    if (known != seen_.end()) {
      return known->second.entry;
    }
    const std::shared_ptr<Entry> entry = hold(
      state_->index,
      [&](Index & index) {
        const auto it = index.entries.find(key);
        return it == index.entries.end() ? std::shared_ptr<Entry>() : it->second;
      });
    if (entry == nullptr) {
      return nullptr;
    }
    seen_[key].entry = entry.get();
    return entry.get();
  }

  // The entry of `key`, to set a `T` as this view: made if it is new (declared).
  template<typename T>
  TypedEntry<T> & entry_to_write(const std::string & key)
  {
    Entry * entry = find(key);
    if (entry == nullptr) {
      // Made outside the lock, and dropped if another view made it meanwhile.
      auto made = std::make_shared<TypedEntry<T>>(key);
      made->type = typeid(T).hash_code();
      made->type_name = demangle(typeid(T).name());
      made->writer = owner_;
      const bool added = hold(
        state_->index, [&](Index & index) {
          const bool inserted = index.entries.emplace(key, made).second;
          if (inserted && index.sealed) {index.late.push_back(key);}
          return inserted;
        });
      if (added) {keys_changed();}
      entry = find(key);
    }
    if (entry->type != typeid(T).hash_code()) {
      throw std::runtime_error(
              "Type mismatch in set(\"" + key + "\")\n  stored type   : " + entry->type_name +
              "\n  provided type : " + demangle(typeid(T).name()));
    }
    if (!can_set(key)) {
      throw std::runtime_error(
              "Another writer in set(\"" + key + "\"): it is written by '" + entry->writer +
              "', not by '" + owner_ + "'");
    }
    return static_cast<TypedEntry<T> &>(*entry);
  }

  // This view set `key`: it sees its own value from now on, not the one it kept.
  void wrote(const std::string & key)
  {
    const auto known = seen_.find(key);
    if (known != seen_.end()) {
      known->second.slot = nullptr;
    }
  }

  [[nodiscard]] bool open(const std::string & key) const
  {
    return hold(
      state_->index,
      [&](Index & index) {
        return std::find(index.open.begin(), index.open.end(), key) != index.open.end();
      });
  }

  // What this view has of `key`, which somebody set.
  Seen & seen_of(const std::string & key) const
  {
    find(key);
    return seen_.at(key);
  }

  // The value (a Slot<T>) this view keeps of a key this cycle, taken now if it has none.
  const void * slot_now(Seen & seen) const
  {
    if (seen.slot == nullptr || seen.cycle != cycle_) {
      if (seen.reader == nullptr) {
        seen.reader = seen.entry->reader();
      }
      seen.slot = seen.reader->latest();
      seen.cycle = cycle_;
    }
    return seen.slot;
  }

  const void * value_of(Seen & seen) const
  {
    // The reader is made by the first look.
    const void * slot = slot_now(seen);
    return seen.reader->value(slot);
  }

  template<typename T>
  const Slot<T> & slot_of(const std::string & key, const char * call) const
  {
    Entry * entry = find(key);
    if (entry == nullptr || !entry->set.load()) {
      throw std::runtime_error(std::string("Key not found in ") + call + ": " + key);
    }
    if (entry->type != typeid(T).hash_code()) {
      throw std::runtime_error(
              std::string("Type mismatch in ") + call + "(\"" + key + "\")\n  stored type   : " +
              entry->type_name + "\n  requested type: " + demangle(typeid(T).name()));
    }
    return *static_cast<const Slot<T> *>(slot_now(seen_.at(key)));
  }

  using Printer = std::function<std::string(const void *)>;

  struct PrinterRegistry
  {
    std::mutex mutex;
    std::unordered_map<std::size_t, Printer> printers;
  };

  // Never destroyed: plugins register printers whose code is in their own library, unloaded
  // before the static destructors of this one run.
  static PrinterRegistry & printer_registry()
  {
    static PrinterRegistry * const registry = new PrinterRegistry();
    return *registry;
  }

  std::shared_ptr<State> state_;
  std::string owner_;
  std::uint64_t cycle_ {1};
  // The keys_version() this view found every key at; none yet.
  std::uint64_t synced_ {std::numeric_limits<std::uint64_t>::max()};
  // The keys this view has used: only its thread touches them.
  mutable std::unordered_map<std::string, Seen> seen_;
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__TYPES__NAVSTATE_HPP_
