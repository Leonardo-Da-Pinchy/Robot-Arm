"""Website drawings in the job window: load the next part, or skip, and report events.

The operator stays the only gate. Loading a part only puts an ordinary local
job into the window; it still has to be planned, checked in RViz and executed
like any other job. This row reads and writes the local inbox
(pinchy_web_bridge.inbox) and never talks to the network.
"""
import time

from python_qt_binding.QtWidgets import QComboBox, QHBoxLayout, QLabel, QMessageBox, QPushButton, QVBoxLayout, QWidget

REFRESH_S = 1.


class InboxControls(QWidget):
    def __init__(self, panel):
        super().__init__(panel)
        self.panel = panel
        self.active = None  # dict(job_id, part, parts, local_job_id)
        self.refreshed = 0.
        self.inbox, self.error = None, ''
        self.connect_inbox()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QHBoxLayout()
        row.addWidget(QLabel('Website drawings:'))
        self.selector = QComboBox()
        self.selector.currentIndexChanged.connect(lambda *_: self.describe())
        row.addWidget(self.selector, 1)
        self.load_button = QPushButton('Load next part')
        self.load_button.clicked.connect(self.load_next)
        self.skip_button = QPushButton('Skip / give up')
        self.skip_button.clicked.connect(self.skip)
        row.addWidget(self.load_button)
        row.addWidget(self.skip_button)
        layout.addLayout(row)
        self.info = QLabel('No website drawings waiting.' if self.inbox else 'Website inbox not available: ' + self.error)
        self.info.setWordWrap(True)
        layout.addWidget(self.info)

    def connect_inbox(self):
        """Use the inbox only once the bridge has created it, so test and offline windows write nothing."""
        try:
            from pinchy_web_bridge.inbox import Inbox
            self.inbox = Inbox(create=False)
        except Exception as error:  # bridge not installed or never started: the window works as before
            self.inbox, self.error = None, str(error)

    # Panel hooks ---------------------------------------------------------------
    def matches(self):
        return bool(self.active) and self.panel.library_active == self.active['local_job_id']

    def report(self, state, detail='', **fields):
        if not self.inbox or not self.matches():
            return
        job_id = self.active['job_id']
        try:
            if state == 'planning' and self.inbox.state(job_id) in ('plan_failed', 'stopped'):
                self.inbox.append(job_id, 'awaiting_operator', 'Operator continues', part=self.active['part'], parts=self.active['parts'])
            self.inbox.append(job_id, state, detail, part=self.active['part'], parts=self.active['parts'], **fields)
        except (OSError, ValueError) as error:
            self.info.setText('Could not record website job state: ' + str(error))
        self.refreshed = 0.

    def on_plan_started(self):
        self.report('planning', f"Planning part {self.active['part']} of {self.active['parts']}" if self.active else '')

    def on_planned(self, success, message):
        if not success:
            self.report('plan_failed', message)

    def on_executing(self):
        self.report('executing', f"Drawing part {self.active['part']} of {self.active['parts']}" if self.active else '')

    def on_finished(self, state, message):
        if not self.matches():
            return
        part, parts = self.active['part'], self.active['parts']
        if state == 'completed':
            if part >= parts:
                self.report('completed', 'All parts drawn', progress=1.)
            else:
                self.report('awaiting_operator', f'Part {part} of {parts} done', progress=round(part / parts, 4))
            self.active = None
        else:
            self.report('stopped', message or 'Stopped')

    # Operator actions ----------------------------------------------------------
    def load_next(self):
        job_id = self.selector.currentData()
        if not self.inbox or not job_id or self.panel.busy:
            return
        try:
            state = self.inbox.state(job_id)
            part = self.inbox.next_part(job_id)
            summary = self.inbox.conversion(job_id) or {}
            if part is None or state not in ('awaiting_operator', 'plan_failed', 'stopped', 'planning'):
                raise ValueError(f'Job is {state}; nothing to load')
            path = self.inbox.part_path(job_id, part)
            self.panel.load_path(str(path))
            local = f"{job_id}.p{part}of{summary['parts']}"
            if self.panel.library_active != local:
                raise ValueError('Part did not load; see the message above')
            self.active = dict(job_id=job_id, part=part, parts=summary['parts'], local_job_id=local)
            self.describe()
        except (OSError, ValueError, KeyError) as error:
            self.info.setText(str(error))

    def skip(self):
        job_id = self.selector.currentData()
        if not self.inbox or not job_id or self.panel.busy:
            return
        state = self.inbox.state(job_id)
        target = 'skipped' if state == 'awaiting_operator' else 'failed' if state in ('plan_failed', 'stopped') else None
        if target is None:
            self.info.setText(f'A {state} job cannot be skipped now')
            return
        if QMessageBox.question(self, 'Website drawing', f'Mark this drawing as {target}? It will leave the list.') != QMessageBox.Yes:
            return
        try:
            self.inbox.append(job_id, target, 'Skipped by the operator' if target == 'skipped' else 'Operator gave up')
            if self.active and self.active['job_id'] == job_id:
                self.active = None
        except (OSError, ValueError) as error:
            self.info.setText(str(error))
        self.refreshed = 0.

    # Display -------------------------------------------------------------------
    def describe(self):
        job_id = self.selector.currentData()
        if not self.inbox or not job_id:
            self.info.setText('No website drawings waiting.')
            return
        try:
            job, summary = self.inbox.job(job_id), self.inbox.conversion(job_id) or {}
            done = len(self.inbox.parts_done(job_id))
            text = (f"“{job['title']}” on {job['target']['patch_id']}: {job['stats']['stroke_count']} strokes, "
                    f"{job['stats']['draw_length_mm']:.0f} mm, {summary.get('parts', '?')} part(s), {done} done; "
                    f"state {self.inbox.state(job_id)}. Air drawing, "
                    + ('measured placement.' if summary.get('placement_verified') else 'placement NOT measured: check the RViz preview against the real object.'))
            if self.inbox.cancel_requested(job_id):
                text += ' The website asked to cancel this drawing; finish or give up.'
            self.info.setText(text)
        except (OSError, ValueError, KeyError) as error:
            self.info.setText(str(error))

    def tick(self):
        if not self.inbox:
            self.load_button.setEnabled(False)
            self.skip_button.setEnabled(False)
            if time.monotonic() - self.refreshed > 5.:
                self.refreshed = time.monotonic()
                self.connect_inbox()
                if self.inbox:
                    self.refreshed = 0.
            return
        idle = not self.panel.busy
        self.load_button.setEnabled(idle and self.selector.count() > 0)
        self.skip_button.setEnabled(idle and self.selector.count() > 0)
        if time.monotonic() - self.refreshed < REFRESH_S:
            return
        self.refreshed = time.monotonic()
        try:
            self.inbox.write_session('hardware' if self.panel.hardware else 'mock', self.active['job_id'] if self.matches() else None)
            jobs = self.inbox.open_jobs()
            current = self.selector.currentData()
            if jobs != [self.selector.itemData(i) for i in range(self.selector.count())]:
                self.selector.blockSignals(True)
                self.selector.clear()
                for job_id in jobs:
                    self.selector.addItem(self.inbox.job(job_id)['title'] + ' — ' + job_id, job_id)
                if current in jobs:
                    self.selector.setCurrentIndex(jobs.index(current))
                self.selector.blockSignals(False)
            self.describe()
        except (OSError, ValueError, KeyError) as error:
            self.info.setText('Website inbox: ' + str(error))
