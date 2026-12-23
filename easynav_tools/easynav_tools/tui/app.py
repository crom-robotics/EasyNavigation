#!/usr/bin/env python3

# Copyright 2025 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The text user interface of EasyNav: a CROM component that reads its topics.

It reads the shared memory EasyNav writes: no ROS 2 node, no network, no thread that spins.
An input keeps what arrives, and the screen looks at it a few times per second.
"""

import asyncio
import sys
import time

from rich.text import Text

from textual import work
from textual.app import App, ComposeResult
from textual.containers import Container, Horizontal, Vertical, VerticalScroll
from textual.widgets import Footer, Label, RichLog, Static, Switch, Tab, Tabs

from ..controller.crom_stats import ps2text, TraceStats
from ..controller.processors import (
    DiagnosticsProcessor,
    EasyNavControlProcessor,
    GoalManagerInfoProcessor,
    MitigationProcessor,
    NavStateProcessor,
    TwistProcessor,
    TwistStampedProcessor,
)

try:
    import crom
except ImportError as error:
    crom, crom_missing = None, error


# Seconds without a word from EasyNav, not running here, to say that it is not running.
SILENCE = 3.0


class Topic:
    """
    A topic of EasyNav while its panel is on, and who shows what arrives.

    What is wrong with it is kept in `error`: one bad topic does not take the others away.
    """

    def __init__(self, processor, show):
        self.processor = processor
        self.show = show
        self.port = None
        self.error: str | None = None
        self.heard = -float('inf')  # When something last came, by time.monotonic().

    def read(self, component) -> None:
        """Show the messages not seen yet, all together and oldest first; never wait."""
        news, error = [], None
        try:
            if self.port is None:
                self.port = component.connect_in(self.processor.TYPE, self.processor.TOPIC)
            self.port.drain(lambda message, _: news.append(message))
        except crom.Error as wrong:
            error = str(wrong)
        if news or error:  # Said until something good comes.
            self.error = error
        if news:
            self.heard = time.monotonic()
            self.show(news)

    def close(self) -> None:
        """Stop reading: EasyNav does not write for nobody."""
        if self.port is not None:
            self.port.close()
        self.port = self.error = None


class EasyNavTabbedApp(App):
    """TUI with Tabs: 'Status' (navigation, diagnostics, NavState, times), 'Commanding', 'CROM'."""

    CSS = """
    Screen {
        layout: vertical;
    }

    #tabs {
        dock: top;
    }

    #notice {
        display: none;
        height: auto;
        padding: 0 1;
        color: $warning;
    }

    #pages {
        height: 1fr;
        width: 100%;
    }

    #status_root {
        layout: horizontal;
        width: 100%;
        height: 100%;
    }

    /* Left 35%: Navigation Status (sub-boxes) on top, Diagnostics + Mitigation stacked below */
    #left_col {
        width: 35%;
        height: 100%;
        layout: vertical;
    }

    /* Right 65%: NavState on top (2/3), Time stats below (1/3) */
    #right_col {
        width: 65%;
        height: 100%;
        layout: vertical;
        margin-left: 1;
    }

    .titled {
        layout: vertical;
        width: 100%;
        height: auto;
        margin-bottom: 1;
    }

    .hdr {
        layout: horizontal;
        height: auto;
        width: 100%;
    }

    .spacer {
        width: 1fr;
    }

    .title {
        padding: 0 1;
        height: auto;
    }

    .box {
        border: round;
        padding: 0 1;
        content-align: left top;
        width: 100%;
        height: auto;
        overflow: auto;
    }

    /* Left column: Navigation Status takes what its sub-boxes need; Diagnostics (a per-key
       state snapshot) and Mitigation (a scrolling narrative log) share the rest below it.
       Right column: NavState and Time stats. */
    #diagnostics_block { height: 1fr; }
    #mitigation_block { height: 1fr; }
    #navstate_block { height: 2fr; }
    #timestats_block { height: 1fr; }

    #diagnostics_wrap { height: 100%; }
    #mitigation_wrap { height: 100%; }
    #navstate_wrap { height: 100%; }
    #timestats_wrap { height: 100%; }

    #navstate_scroll { height: 1fr; width: 100%; }

    #rl_mitigation { height: 1fr; width: 100%; }

    #navstatus_block { height: auto; }
    #navstatus_box   { height: auto; }

    .navstatus_item {}

    #page_commanding {
        border: round;
        padding: 1 2;
        content-align: left top;
        width: 100%;
        height: 100%;
        overflow: auto;
    }

    #page_crom {
        border: round;
        padding: 1 2;
        width: 100%;
        height: 100%;
    }
    """

    BINDINGS = [
        ('q', 'quit', 'Salir'),
        ('ctrl+c', 'quit', 'Salir'),
        ('1', 'show_status', 'Tab Status'),
        ('2', 'show_commanding', 'Tab Commanding'),
        ('3', 'show_crom', 'Tab CROM'),
    ]

    # How often the screen looks at the topics, in seconds: what an eye reads. Drawing is
    # what costs, not reading; what came in between is not lost, CROM keeps it.
    LOOK_EVERY = 0.5

    def __init__(self, arguments: list | None = None, **kwargs):
        super().__init__(**kwargs)

        # Its namespace (--ros-args -r __ns:=...) is that of the EasyNav it shows.
        self.component = crom.Component('easynav_tui_status_commanding', arguments=arguments)
        self.topics = {
            'twist': Topic(TwistProcessor, self.show_twist),
            'twist_stamped': Topic(TwistStampedProcessor, self.show_twist_stamped),
            'control': Topic(EasyNavControlProcessor, self.show_control),
            'goal_info': Topic(GoalManagerInfoProcessor, self.show_goal_info),
            'navstate': Topic(NavStateProcessor, self.show_navstate),
            'diagnostics': Topic(DiagnosticsProcessor, self.show_diagnostics),
            'mitigation': Topic(MitigationProcessor, self.show_mitigation),
        }
        self.page = ''
        self.elsewhere = False  # EasyNav speaks, and does not run on this machine.
        # The panels somebody switched off: neither read nor shown.
        self.off: set[str] = set()

        self.diagnostics = DiagnosticsProcessor()
        self.trace_stats = TraceStats(namespace=self.component.namespace)
        self._twist_text = self._twist_stamped_text = ''
        self._navstate_text = Text(NavStateProcessor.WAITING)
        self._timestats_text = Text(TraceStats.rows2text([]), no_wrap=True)

    def compose(self) -> ComposeResult:
        yield Tabs(
            Tab('Status', id='tab_status'),
            Tab('Commanding', id='tab_commanding'),
            Tab('CROM', id='tab_crom'),
            id='tabs',
        )

        # Only seen when there is something to say: EasyNav does not run, a topic is wrong.
        self.st_notice = Static(id='notice')
        yield self.st_notice

        with Container(id='pages'):
            # Status page
            with Container(id='page_status'):
                with Horizontal(id='status_root'):
                    # LEFT column: Navigation Status, then Diagnostics + Mitigation below
                    with Vertical(id='left_col'):
                        with Vertical(id='navstatus_block', classes='titled'):
                            yield Label('Navigation Status', classes='title')
                            with Vertical(id='navstatus_box', classes='box'):
                                # 1) Navigation Control
                                with Vertical(classes='titled'):
                                    yield Label('Navigation Control', classes='title')
                                    self.box_nav_control = Static(
                                        'Esperando NavigationControl…',
                                        classes='box navstatus_item'
                                    )
                                    yield self.box_nav_control
                                # 2) Goal Info
                                with Vertical(classes='titled'):
                                    yield Label('Goal Info', classes='title')
                                    self.box_goal_info = Static(
                                        'Esperando GoalManagerInfo…',
                                        classes='box navstatus_item'
                                    )
                                    yield self.box_goal_info
                                # 3) Twist
                                with Vertical(classes='titled'):
                                    yield Label('Twist', classes='title')
                                    self.box_twist = Static(
                                        'Esperando Twist/TwistStamped…',
                                        classes='box navstatus_item'
                                    )
                                    yield self.box_twist

                        # Diagnostics (switch inside border)
                        with Vertical(id='diagnostics_block', classes='titled'):
                            with Vertical(id='diagnostics_wrap', classes='box'):
                                with Horizontal(classes='hdr'):
                                    yield Label('Diagnostics', classes='title')
                                    yield Static('', classes='spacer')
                                    yield Switch(value=True, id='sw_diagnostics')
                                self.st_diagnostics = Static('Diagnostics: esperando…')
                                yield self.st_diagnostics

                        # Mitigation (switch inside border): scrolling narrative log of what
                        # active RecoveryMitigationBase plugins report doing, cleared once
                        # DiagnosticRecoveryManager's "resolved" sentinel arrives for that episode.
                        with Vertical(id='mitigation_block', classes='titled'):
                            with Vertical(id='mitigation_wrap', classes='box'):
                                with Horizontal(classes='hdr'):
                                    yield Label('Mitigation', classes='title')
                                    yield Static('', classes='spacer')
                                    yield Switch(value=True, id='sw_mitigation')
                                # Bounded: an unresolved diagnostic may report for a long time.
                                self.rl_mitigation = RichLog(
                                    id='rl_mitigation', markup=True, wrap=True, auto_scroll=True,
                                    max_lines=500)
                                yield self.rl_mitigation

                    # RIGHT column: NavState, then Time stats
                    with Vertical(id='right_col'):
                        # NavState (switch inside border): every key and its value
                        with Vertical(id='navstate_block', classes='titled'):
                            with Vertical(id='navstate_wrap', classes='box'):
                                with Horizontal(classes='hdr'):
                                    yield Label('NavState', classes='title')
                                    yield Static('', classes='spacer')
                                    yield Switch(value=True, id='sw_navstate')
                                with VerticalScroll(id='navstate_scroll'):
                                    self.st_navstate = Static(self._navstate_text)
                                    yield self.st_navstate

                        # Time stats (switch inside border)
                        with Vertical(id='timestats_block', classes='titled'):
                            with Vertical(id='timestats_wrap', classes='box'):
                                with Horizontal(classes='hdr'):
                                    yield Label('Time stats', classes='title')
                                    yield Static('', classes='spacer')
                                    yield Switch(value=True, id='sw_timestats')
                                self.st_timestats = Static(self._timestats_text)
                                yield self.st_timestats

            # Commanding page
            self.page_commanding = Static(
                'Esperando mensajes TwistStamped…\n\nSalir: "q" o "Ctrl+C"',
                id='page_commanding',
            )
            yield self.page_commanding

            # CROM page: every component and cycle of EasyNav, as `crom ps` counts them
            with VerticalScroll(id='page_crom'):
                self.page_crom = Static('Nothing runs yet')
                yield self.page_crom

        yield Footer()

    def on_mount(self) -> None:
        self._show_page('status')
        self.set_interval(self.LOOK_EVERY, self.read_topics)
        self.set_interval(1.0, self.look_around)

    def on_unmount(self) -> None:
        for topic in self.topics.values():
            topic.close()
        self.component.close()

    # ---------- What CROM gives ----------
    def read_topics(self) -> None:
        """Show what arrived since the last look."""
        if crom.why():  # A signal asked the program to stop.
            self.exit()
            return
        for name, topic in self.topics.items():
            if name not in self.off:
                topic.read(self.component)

    def look_around(self) -> None:
        """Say what is missing; and the diagnostics again: one nobody repeats gets old."""
        notices = [topic.error for topic in self.topics.values() if topic.error]
        self.elsewhere = False
        namespace = self.component.namespace
        try:
            self.component.observe(f"{namespace.rstrip('/')}/system_node")
        except crom.Error:
            # Not on this machine: on another one, if what it says keeps coming.
            last = max(topic.heard for topic in self.topics.values())
            self.elsewhere = time.monotonic() - last <= SILENCE
            if not self.elsewhere:
                notices.insert(0, f'EasyNav is not running in {namespace}: waiting')
        self._update(self.st_notice, Text('\n'.join(notices)))
        self.st_notice.display = bool(notices)
        self._update_diagnostics()

    @work(exclusive=True, group='timestats')
    async def follow_time_stats(self) -> None:
        """While the table is seen, ask what each step and span took."""
        while self.page == 'status' and 'timestats' not in self.off:
            rows = await asyncio.to_thread(self.trace_stats.poll)
            table = TraceStats.rows2text(rows, self.trace_stats.error)
            if self.elsewhere and not rows:
                table = 'EasyNav runs on another machine: its times are measured, and seen, there'
            self._timestats_text = Text(table, no_wrap=True)
            self._update(self.st_timestats, self._timestats_text)
            await asyncio.sleep(self.trace_stats.window)  # Until all it says is new.

    @work(exclusive=True, group='ps')
    async def follow_components(self) -> None:
        """While the page is seen, ask how each component runs, once a second."""
        while self.page == 'crom':
            try:
                # In a thread: the other machines of the domain, if any, are asked too.
                answer = await asyncio.to_thread(crom.system_view, 'ps')
                table = ps2text(answer, self.component.namespace)
            except crom.Error as error:
                table = str(error)
            self._update(self.page_crom, Text(table, no_wrap=True))
            await asyncio.sleep(1.0)

    # ---------- Tabs <-> Pages ----------
    def on_tabs_tab_activated(self, event: Tabs.TabActivated) -> None:
        self._show_page(event.tab.id.removeprefix('tab_'))

    def action_show_status(self) -> None:
        self.query_one(Tabs).active = 'tab_status'

    def action_show_commanding(self) -> None:
        self.query_one(Tabs).active = 'tab_commanding'

    def action_show_crom(self) -> None:
        self.query_one(Tabs).active = 'tab_crom'

    def _show_page(self, which: str) -> None:
        if which == self.page:
            return
        self.page = which
        for page in ('status', 'commanding', 'crom'):
            self.query_one(f'#page_{page}').display = page == which
        self.follow_time_stats()
        self.follow_components()

    # ---------- Switch handling ----------
    def on_switch_changed(self, event: Switch.Changed) -> None:
        panel = event.switch.id.removeprefix('sw_')
        if event.value:
            self.off.discard(panel)
        else:
            self.off.add(panel)
            if panel in self.topics:
                self.topics[panel].close()

        # Off, an empty panel; on again, what it said last, until there are news.
        if panel == 'navstate':
            self.st_navstate.update(self._navstate_text if event.value else '')
        elif panel == 'diagnostics':
            self.st_diagnostics.update(self.diagnostics.text() if event.value else '')
        elif panel == 'timestats':
            self.st_timestats.update(self._timestats_text if event.value else '')
            self.follow_time_stats()
        elif panel == 'mitigation' and not event.value:
            self.rl_mitigation.clear()

    # ---------- What arrived, shown: the last message, or all of them ----------
    @staticmethod
    def _update(box: Static, content) -> None:
        # Drawing is what costs: only what changed.
        if box.content != content:
            box.update(content)

    def show_control(self, news: list) -> None:
        self._update(self.box_nav_control, EasyNavControlProcessor.msg2text(news[-1]))

    def show_goal_info(self, news: list) -> None:
        self._update(self.box_goal_info, GoalManagerInfoProcessor.msg2text(news[-1]))

    def show_twist(self, news: list) -> None:
        self._twist_text = TwistProcessor.msg2text(news[-1])
        self._update_twist()

    def show_twist_stamped(self, news: list) -> None:
        self._twist_stamped_text = TwistStampedProcessor.msg2text(news[-1])
        self._update_twist()

    def _update_twist(self) -> None:
        texts = (self._twist_text, self._twist_stamped_text)
        self._update(self.box_twist, '\n\n'.join(text for text in texts if text))

    def show_navstate(self, news: list) -> None:
        # A Text, never markup: the values name frames in brackets ("[map]").
        self._navstate_text = Text(NavStateProcessor.render(news[-1].data))
        self._update(self.st_navstate, self._navstate_text)

    def show_diagnostics(self, news: list) -> None:
        for message in news:  # Each writer says its own.
            self.diagnostics.merge(message)
        self._update_diagnostics()

    def _update_diagnostics(self) -> None:
        if 'diagnostics' not in self.off:
            self._update(self.st_diagnostics, self.diagnostics.text())

    def show_mitigation(self, news: list) -> None:
        for message in news:
            if MitigationProcessor.is_resolved_sentinel(message):
                self.rl_mitigation.clear()  # The episode ended.
            else:
                self.rl_mitigation.write(MitigationProcessor.msg2line(message))


def run_app() -> None:
    if crom is None:
        sys.exit(f'tui: CROM is needed and is not here: source its workspace ({crom_missing})')
    crom.init()
    EasyNavTabbedApp().run()


if __name__ == '__main__':
    run_app()
