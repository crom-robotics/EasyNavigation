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


import atexit
import math
import os
import sys

import rclpy
from rclpy.executors import ExternalShutdownException

from rich.text import Text

from textual.app import App, ComposeResult
from textual.containers import Container, Horizontal, Vertical, VerticalScroll
from textual.widgets import Footer, Label, RichLog, Static, Switch, Tab, Tabs

from ..controller.ros_controllers import (
    CromPs,
    DiagnosticsProcessor,
    EasyNavControlProcessor,
    GoalManagerInfoProcessor,
    MitigationProcessor,
    NavStateProcessor,
    TraceStats,
    TwistProcessor,
    TwistStampedProcessor,
)


# Prefer vendored textual package inside easynav_tools/vendor.
_vendor_dir = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', 'vendor'))
if os.path.isdir(_vendor_dir) and _vendor_dir not in sys.path:
    sys.path.insert(0, _vendor_dir)


class EasyNavTabbedApp(App):
    """TUI with Tabs: 'Status' (navigation, diagnostics, NavState, times), 'Commanding', 'CROM'."""

    CSS = """
    Screen {
        layout: vertical;
    }

    #tabs {
        dock: top;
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

    def __init__(self, **kwargs):
        super().__init__(**kwargs)

        # ROS 2 init
        rclpy.init(args=None)
        atexit.register(self._ros_shutdown)
        self.node = rclpy.create_node('easynav_tui_status_commanding')

        # ROS 2 subscribers
        self.subs = {}
        self.subs['twist_subscriber'] = TwistProcessor(self.node, self.twist_callback)
        self.subs['twist_stamped_subscriber'] = TwistStampedProcessor(
            self.node, self.twist_stamped_callback
        )
        self.subs['easynav_control'] = EasyNavControlProcessor(self.node, self.control_callback)
        self.subs['goal_info'] = GoalManagerInfoProcessor(self.node, self.goal_info_callback)

        # Widget refs
        self.st_diagnostics: Static | None = None
        self.rl_mitigation: RichLog | None = None
        self.st_timestats: Static | None = None
        self.page_commanding: Static | None = None

        # Sub-boxes inside 'Navigation Status'
        self.box_nav_control: Static | None = None
        self.box_goal_info: Static | None = None
        self.box_twist: Static | None = None

        # Switch state and buffers
        self.diagnostics_enabled = True
        self.mitigation_enabled = True
        self.navstate_enabled = True
        self.timestats_enabled = True
        self._last_diagnostics_text: Text | str = ''
        self._last_navstate_text: Text | str = ''
        self._last_timestats_text: Text | str = ''

        # Cached last twist texts
        self._last_twist_text = '—'
        self._last_twiststamped_text = '—'

        # What CROM traced of each step and span; self.node's namespace already reflects any
        # "-r __ns:=..." the TUI was launched with: only that EasyNav's spans are shown.
        self.trace_stats = TraceStats(namespace=self.node.get_namespace())

        # The NavState: the text EasyNav writes on 'easynav_navstate' while it is read.
        self.st_navstate: Static | None = None

        # How each component runs (rates, held, late and skipped cycles), as CROM counts it.
        self.page_crom: Static | None = None
        self.crom_ps = CromPs(namespace=self.node.get_namespace())

    def compose(self) -> ComposeResult:
        yield Tabs(
            Tab('Status', id='tab_status'),
            Tab('Commanding', id='tab_commanding'),
            Tab('CROM', id='tab_crom'),
            id='tabs',
        )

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
                                    self._last_navstate_text = self._render_navstate(None)
                                    self.st_navstate = Static(self._last_navstate_text)
                                    yield self.st_navstate

                        # Time stats (switch inside border)
                        with Vertical(id='timestats_block', classes='titled'):
                            with Vertical(id='timestats_wrap', classes='box'):
                                with Horizontal(classes='hdr'):
                                    yield Label('Time stats', classes='title')
                                    yield Static('', classes='spacer')
                                    yield Switch(value=True, id='sw_timestats')
                                # start with placeholder; will be replaced by log data
                                initial_table = self._render_time_stats_table([])
                                self._last_timestats_text = initial_table
                                self.st_timestats = Static(initial_table)
                                yield self.st_timestats

            # Commanding page
            self.page_commanding = Static(
                'Esperando mensajes TwistStamped…\n\nSalir: "q" o "Ctrl+C"',
                id='page_commanding',
            )
            yield self.page_commanding

            # CROM page: every component and cycle of EasyNav, as `crom ps` counts them
            with VerticalScroll(id='page_crom'):
                self.page_crom = Static(Text(CromPs.text(None, self.crom_ps.error), no_wrap=True))
                yield self.page_crom

        yield Footer()

    def on_mount(self) -> None:
        self._show_page('status')
        # ROS polling
        self.set_interval(0.05, self._ros_spin_once)
        # create Diagnostics sub if switch is ON
        if self.query_one('#sw_diagnostics', Switch).value:
            self.subs['diagnostics'] = DiagnosticsProcessor(
                self.node, self.diagnostics_callback)
        # create Mitigation sub if switch is ON
        if self.query_one('#sw_mitigation', Switch).value:
            self.subs['mitigation'] = MitigationProcessor(
                self.node, self.mitigation_callback)
        # Time stats: from `crom trace stats`, asked in a thread of its own once a second
        self.trace_stats.start()
        self.set_interval(1.0, self._poll_time_stats_log)
        # create NavState sub if switch is ON
        if self.query_one('#sw_navstate', Switch).value:
            self.subs['navstate'] = NavStateProcessor(self.node, self.navstate_callback)
        # Diagnostics: again once a second, so that what nobody repeats is seen to be old
        self.set_interval(1.0, self._update_diagnostics)
        # CROM: `crom ps`, asked in a thread of its own once a second
        self.crom_ps.start()
        self.set_interval(1.0, self._poll_crom_ps)

    # ---------- Tabs <-> Pages ----------
    def on_tabs_tab_activated(self, event: Tabs.TabActivated) -> None:
        if event.tab.id == 'tab_status':
            self._show_page('status')
        elif event.tab.id == 'tab_commanding':
            self._show_page('commanding')
        elif event.tab.id == 'tab_crom':
            self._show_page('crom')

    def action_show_status(self) -> None:
        self.query_one(Tabs).active = 'tab_status'
        self._show_page('status')

    def action_show_commanding(self) -> None:
        self.query_one(Tabs).active = 'tab_commanding'
        self._show_page('commanding')

    def action_show_crom(self) -> None:
        self.query_one(Tabs).active = 'tab_crom'
        self._show_page('crom')

    def _show_page(self, which: str) -> None:
        self.query_one('#page_status', Container).display = which == 'status'
        self.query_one('#page_commanding', Static).display = which == 'commanding'
        self.query_one('#page_crom', VerticalScroll).display = which == 'crom'

    def _update_diagnostics(self) -> None:
        processor = self.subs.get('diagnostics')
        if processor is None:
            return
        self._last_diagnostics_text = processor.text()
        if self.diagnostics_enabled and self.st_diagnostics is not None:
            self.st_diagnostics.update(self._last_diagnostics_text)

    def _poll_crom_ps(self) -> None:
        """Show what `crom ps` said last."""
        table = self.crom_ps.latest()
        if self.page_crom is not None and (table is not None or self.crom_ps.error):
            self.page_crom.update(Text(CromPs.text(table, self.crom_ps.error), no_wrap=True))

    # ---------- Switch handling ----------
    def on_switch_changed(self, event: Switch.Changed) -> None:
        if event.switch.id == 'sw_diagnostics':
            self.diagnostics_enabled = event.value
            if event.value:
                # ON: (re)create subscriber and restore last content
                self.subs['diagnostics'] = DiagnosticsProcessor(
                    self.node, self.diagnostics_callback)
                if self.st_diagnostics:
                    self.st_diagnostics.update(self._last_diagnostics_text)
            else:
                # OFF: clear UI and destroy subscriber to free resources
                if self.st_diagnostics:
                    self.st_diagnostics.update('')
                sub = self.subs.pop('diagnostics', None)
                if sub is not None and hasattr(sub, 'destroy'):
                    try:
                        sub.destroy()
                    except Exception:
                        pass

        elif event.switch.id == 'sw_mitigation':
            self.mitigation_enabled = event.value
            if event.value:
                # ON: (re)create subscriber. Unlike Diagnostics/NavState there is no single
                # "last text" to restore -- Mitigation is a running log, not a state snapshot --
                # so it simply starts collecting new lines again.
                self.subs['mitigation'] = MitigationProcessor(
                    self.node, self.mitigation_callback)
            else:
                # OFF: clear the log and destroy subscriber to free resources
                if self.rl_mitigation:
                    self.rl_mitigation.clear()
                sub = self.subs.pop('mitigation', None)
                if sub is not None and hasattr(sub, 'destroy'):
                    try:
                        sub.destroy()
                    except Exception:
                        pass

        elif event.switch.id == 'sw_navstate':
            self.navstate_enabled = event.value
            if event.value:
                # ON: (re)create subscriber and restore last content
                if 'navstate' not in self.subs:
                    self.subs['navstate'] = NavStateProcessor(
                        self.node, self.navstate_callback)
                if self.st_navstate:
                    self.st_navstate.update(self._last_navstate_text)
            else:
                # OFF: clear UI and destroy subscriber: EasyNav stops writing the text
                if self.st_navstate:
                    self.st_navstate.update('')
                sub = self.subs.pop('navstate', None)
                if sub is not None and hasattr(sub, 'destroy'):
                    try:
                        sub.destroy()
                    except Exception:
                        pass

        elif event.switch.id == 'sw_timestats':
            self.timestats_enabled = event.value
            if not event.value and self.st_timestats:
                self.st_timestats.update('')
            elif event.value and self.st_timestats:
                self.st_timestats.update(self._last_timestats_text)

    # ---------- ROS polling ----------
    def _ros_spin_once(self) -> None:
        try:
            if rclpy.ok():
                rclpy.spin_once(self.node, timeout_sec=0.0)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    def set_navstate_text(self, text: str | None) -> None:
        self._last_navstate_text = self._render_navstate(text)
        if self.st_navstate is not None:
            if self.navstate_enabled:
                self.st_navstate.update(self._last_navstate_text)
            else:
                self.st_navstate.update('')

    def set_time_stats_rows(self, rows) -> None:
        table = self._render_time_stats_table(rows, self.trace_stats.error)
        self._last_timestats_text = table
        if self.st_timestats is not None:
            if self.timestats_enabled:
                self.st_timestats.update(table)
            else:
                self.st_timestats.update('')

    # ---------- Formatting helpers ----------

    @staticmethod
    def _render_navstate(text: str | None) -> Text:
        # A Text, never markup: the values name frames in brackets ("[map]").
        return Text(NavStateProcessor.render(text))

    @staticmethod
    def _render_time_stats_table(rows, error=None) -> Text:
        return Text(TraceStats.rows2text(rows, error), no_wrap=True)

    @staticmethod
    def _quat_to_yaw(q) -> float:
        x, y, z, w = q.x, q.y, q.z, q.w
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    # ---------- ROS callbacks ----------

    def control_callback(self, msg) -> None:
        if self.box_nav_control is None:
            return

        text = EasyNavControlProcessor.msg2text(msg)
        self.box_nav_control.update(text)

    def goal_info_callback(self, msg) -> None:
        if self.box_goal_info is None:
            return

        text = GoalManagerInfoProcessor.msg2text(msg)
        self.box_goal_info.update(text)

    def twist_callback(self, msg) -> None:
        self._last_twist_text = TwistProcessor.msg2text(msg)
        self._update_twist_box()

    def twist_stamped_callback(self, msg) -> None:
        self._last_twiststamped_text = TwistStampedProcessor.msg2text(msg)
        self._update_twist_box()

    def navstate_callback(self, msg) -> None:
        self.set_navstate_text(NavStateProcessor.msg2text(msg))

    def diagnostics_callback(self, msg) -> None:
        # Every status known, not only those of this message: each writer says its own.
        self._update_diagnostics()

    def mitigation_callback(self, msg) -> None:
        if not self.mitigation_enabled or self.rl_mitigation is None:
            return
        if MitigationProcessor.is_resolved_sentinel(msg):
            # DiagnosticRecoveryManager's "clear your log" marker: the episode ended.
            self.rl_mitigation.clear()
            return
        self.rl_mitigation.write(MitigationProcessor.msg2line(msg))

    def _update_twist_box(self) -> None:
        if self.box_twist is None:
            return
        parts = []
        if self._last_twist_text != '—':
            parts.append(self._last_twist_text)
        if self._last_twiststamped_text != '—':
            parts.append(self._last_twiststamped_text)
        self.box_twist.update('\n\n'.join(parts) if parts else 'Esperando Twist/TwistStamped…')

    def _poll_time_stats_log(self) -> None:
        """Show what `crom trace stats` said last."""
        rows = self.trace_stats.latest()
        if rows is not None or self.trace_stats.error:
            self.set_time_stats_rows(rows or [])

    def _ros_shutdown(self) -> None:
        self.trace_stats.stop()
        self.crom_ps.stop()
        if rclpy.ok():
            try:
                self.node.destroy_node()
            except Exception:
                pass
            rclpy.shutdown()


if __name__ == '__main__':
    EasyNavTabbedApp().run()


def run_app() -> None:
    EasyNavTabbedApp().run()
