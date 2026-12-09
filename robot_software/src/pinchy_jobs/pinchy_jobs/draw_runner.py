"""Draw window: pick a website drawing from the local inbox and draw all of it.

    ros2 run pinchy_jobs draw_runner        (robot terminal: `draw`)

Lists every drawing in ~/pinchy_inbox with its state, shows the platform object
the drawing needs, and runs the whole drawing: each part is planned by the
shared motion server (/pinchy_motion/plan_job) and, once its plan is accepted,
executed (/pinchy_motion/execute_plan), then the next part, until done.

It adds no planner, controller or servo writer: it is a client of the same
services as the job window. No pen pickup or gripper steps are generated; the
pen must already be held. Drawings are pen-up ("air") traces unless the drawing
setup says otherwise. Website state events are written through the inbox state
machine; a drawing that already finished can be drawn again as a local re-run,
which reports nothing to the website.
"""
import json,sys,time
from pathlib import Path

OPEN_STATES=('awaiting_operator','plan_failed','stopped')
STATE_TEXT=dict(received='Received (not converted)',converted='Converted',awaiting_operator='Waiting to draw',planning='Planning',plan_failed='Plan failed',
    executing='Drawing',stopped='Stopped part-way',completed='Drawn',skipped='Skipped',cancelled='Cancelled on website',failed='Gave up',rejected='Rejected')


def job_rows(inbox):
    """One row per stored drawing, newest first. Unreadable folders are listed with their error."""
    rows=[]
    for job_id in inbox.received_jobs():
        try:
            job=inbox.job(job_id);state=inbox.state(job_id);summary=inbox.conversion(job_id) or {}
            rows.append(dict(job_id=job_id,title=job.get('title') or 'Untitled',object=job['target']['object'],patch_id=job['target']['patch_id'],
                strokes=job['stats']['stroke_count'],length_mm=job['stats']['draw_length_mm'],state=state,received=inbox.ack(job_id).get('at',''),
                parts=summary.get('parts'),done=len(inbox.parts_done(job_id)),cancel_requested=inbox.cancel_requested(job_id),error=summary.get('error','')))
        except Exception as error:
            rows.append(dict(job_id=job_id,title='(unreadable)',object='',patch_id='',strokes=0,length_mm=0.,state='rejected',received='',parts=None,done=0,cancel_requested=False,error=str(error)))
    return sorted(rows,key=lambda r:r['received'],reverse=True)


def prepare(inbox,job_id,setup):
    """Convert the drawing with the current platform/object snapshot. Returns (parts, first part number, reportable)."""
    from pinchy_motion.drawing_jobs import convert
    job=inbox.job(job_id)
    if job['target']['object']!=setup['mounted']['object']:raise ValueError(f"This drawing is for the {job['target']['object']}; the saved setup has the {setup['mounted']['object']}")
    result=convert(job,setup);parts=result['parts'];state=inbox.state(job_id);reportable=state in OPEN_STATES
    first=1
    if reportable:
        done=inbox.parts_done(job_id)
        if done and (inbox.conversion(job_id) or {}).get('parts')!=len(parts):raise ValueError('Part count changed after some parts were drawn; give up this drawing and submit it again')
        if not done:inbox.write_conversion(job_id,parts,result['summary'])
        first=next((n for n in range(1,len(parts)+1) if n not in done),None)
        if first is None:raise ValueError('Every part of this drawing is already drawn')
    return parts,first,reportable


class Reporter:
    """Writes website job events for one run; silent for a local re-run."""
    def __init__(self,inbox,job_id,parts,enabled):self.inbox=inbox;self.job_id=job_id;self.parts=parts;self.enabled=enabled;self.error=''
    def event(self,state,detail,part,**fields):
        if not self.enabled:return
        try:
            if state=='planning' and self.inbox.state(self.job_id) in ('plan_failed','stopped'):
                self.inbox.append(self.job_id,'awaiting_operator','Operator continues',part=part,parts=self.parts)
            self.inbox.append(self.job_id,state,detail,part=part,parts=self.parts,**fields)
        except (OSError,ValueError) as error:self.error=str(error)


def main():
    import signal
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from python_qt_binding.QtCore import QTimer,Qt
    from python_qt_binding.QtGui import QBrush,QColor
    from python_qt_binding.QtWidgets import (QApplication,QWidget,QHBoxLayout,QVBoxLayout,QLabel,QPushButton,QCheckBox,QTableWidget,QTableWidgetItem,
        QHeaderView,QAbstractItemView,QProgressBar)
    from pinchy_motion_interfaces.srv import PlanJob
    from pinchy_motion_interfaces.action import ExecutePlan
    from pinchy_motion.platform_box import PlatformBox
    from pinchy_motion.planning_progress import progress_text
    from pinchy_web_bridge.inbox import Inbox

    COLOURS=dict(completed='#208040',awaiting_operator='#1a4fa0',plan_failed='#b00020',stopped='#b06000',failed='#808080',skipped='#808080',cancelled='#808080',rejected='#808080')

    class DrawRunner(QWidget):
        def __init__(self,node,inbox=None):
            super().__init__();self.node=node;self.inbox=inbox or Inbox(create=True);self.setWindowTitle('Pinchy drawings')
            self.executor=SingleThreadedExecutor(context=node.context);self.executor.add_node(node)
            self.status={};self.status_at=0.;self.rows=[];self.run=None;self.goal=None;self.refreshed=0.
            outer=QHBoxLayout(self);left=QVBoxLayout();outer.addLayout(left,3)
            self.banner=QLabel('Waiting for the robot');left.addWidget(self.banner)
            left.addWidget(QLabel('Drawings in the inbox (newest first). Pick one, then draw it.'))
            self.table=QTableWidget(0,6);self.table.setHorizontalHeaderLabels(['Drawing','Object / face','Strokes','Length','State','Received'])
            self.table.setSelectionBehavior(QAbstractItemView.SelectRows);self.table.setSelectionMode(QAbstractItemView.SingleSelection);self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
            self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents);self.table.horizontalHeader().setSectionResizeMode(0,QHeaderView.Stretch)
            self.table.itemSelectionChanged.connect(self.selected);left.addWidget(self.table,1)
            self.detail=QLabel('No drawing selected.');self.detail.setWordWrap(True);left.addWidget(self.detail)
            self.physical=QCheckBox('Confirm physical execution: the arm will move, pen already held, platform clear');left.addWidget(self.physical)
            row=QHBoxLayout();self.preview_button=QPushButton('Plan first part only (preview)');self.preview_button.clicked.connect(lambda:self.start(False))
            self.draw_button=QPushButton('Plan and draw whole drawing');self.draw_button.clicked.connect(lambda:self.start(True))
            self.stop_button=QPushButton('Stop / hold');self.stop_button.clicked.connect(self.stop);self.skip_button=QPushButton('Give up on this drawing');self.skip_button.clicked.connect(self.give_up)
            for b in (self.preview_button,self.draw_button,self.stop_button,self.skip_button):row.addWidget(b)
            left.addLayout(row);self.progress=QProgressBar();self.progress.setRange(0,100);left.addWidget(self.progress)
            self.notice=QLabel('');self.notice.setWordWrap(True);left.addWidget(self.notice)
            self.platform=PlatformBox(node,lambda data,path:None);outer.addWidget(self.platform,1)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String,'/pinchy_motion/status',self.on_status,qos)
            self.planner=node.create_client(PlanJob,'/pinchy_motion/plan_job');self.execution=ActionClient(node,ExecutePlan,'/pinchy_motion/execute_plan');self.stopper=node.create_client(Trigger,'/pinchy_motion/stop')
            self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(50);self.resize(1250,640);self.refresh()
        # State ---------------------------------------------------------------
        def on_status(self,message):self.status=json.loads(message.data);self.status_at=time.monotonic()
        def hardware(self):return bool(self.status.get('hardware'))
        def ready(self):return time.monotonic()-self.status_at<1.5 and bool(self.status.get('ready'))
        def current(self):
            row=self.table.currentRow();return self.rows[row] if 0<=row<len(self.rows) else None
        def refresh(self):
            rows=job_rows(self.inbox);keep=(self.current() or {}).get('job_id')
            if [(r['job_id'],r['state'],r['done']) for r in rows]!=[(r['job_id'],r['state'],r['done']) for r in self.rows]:
                self.rows=rows;self.table.blockSignals(True);self.table.setRowCount(len(rows))
                for i,r in enumerate(rows):
                    state=STATE_TEXT.get(r['state'],r['state'])+(f" ({r['done']}/{r['parts']} parts)" if r['parts'] and r['parts']>1 else '')
                    for column,text in enumerate([r['title'],r['patch_id'],str(r['strokes']),f"{r['length_mm']:.0f} mm",state,r['received'][:19].replace('T',' ')]):
                        item=QTableWidgetItem(text)
                        if column==4 and r['state'] in COLOURS:item.setForeground(QBrush(QColor(COLOURS[r['state']])))
                        self.table.setItem(i,column,item)
                index=next((i for i,r in enumerate(rows) if r['job_id']==keep),-1)
                if index>=0:self.table.selectRow(index)
                self.table.blockSignals(False)
            self.describe()
        def describe(self):
            r=self.current()
            if not r:self.detail.setText('No drawing selected.');return
            how=('Will report progress to the website.' if r['state'] in OPEN_STATES else 'Already '+STATE_TEXT.get(r['state'],r['state']).lower()+': drawing it again is a local re-run and reports nothing to the website.')
            text=f"“{r['title']}” ({r['job_id']}) needs the {r['object']} on the platform, face {r['patch_id']}. {how}"
            if r['cancel_requested']:text+=' The website asked to cancel this drawing.'
            if r['error']:text+=' Problem: '+r['error']
            self.detail.setText(text)
        def selected(self):
            r=self.current()
            if r and r['object'] and not self.run:
                try:self.platform.select_object(r['object'])
                except ValueError as error:self.notice.setText(str(error))
            self.describe()
        # Running -------------------------------------------------------------
        def start(self,execute):
            r=self.current()
            if self.run or not r:return
            if not self.ready():self.notice.setText('Robot not ready: '+str(self.status.get('reason') or 'no fresh status from the motion server'));return
            if execute and self.hardware() and not self.physical.isChecked():self.notice.setText('Tick “Confirm physical execution” first.');return
            self.run=dict(job_id=r['job_id'],title=r['title'],execute=execute,stage='showing object');self.notice.setText(f"Showing the {r['object']} at the saved platform position…")
            try:
                self.platform.select_object(r['object']);self.platform.save(on_done=self.object_shown)
            except Exception as error:self.fail(str(error))
        def object_shown(self,ok,message):
            if not self.run or self.run.get('stage')!='showing object':return
            if not ok:self.fail('Could not show the object in the scene: '+message);return
            try:
                parts,first,reportable=prepare(self.inbox,self.run['job_id'],self.platform.setup)
                self.run.update(parts=parts,part=first,reporter=Reporter(self.inbox,self.run['job_id'],len(parts),reportable and self.run['execute']))
                self.plan_part()
            except Exception as error:self.fail(str(error))
        def plan_part(self):
            run=self.run;n,total=run['part'],len(run['parts']);run['stage']='planning';self.progress.setRange(0,0)
            self.notice.setText(f'Planning part {n} of {total}; no motion sent.');run['reporter'].event('planning',f'Planning part {n} of {total}',n)
            if not self.planner.service_is_ready():self.fail('Motion planning server unavailable',plan_failed=True);return
            self.planner.call_async(PlanJob.Request(job_json=json.dumps(run['parts'][n-1]))).add_done_callback(self.planned)
        def planned(self,future):
            run=self.run
            if not run or run.get('stage')!='planning':return
            self.progress.setRange(0,100)
            try:
                result=future.result();qualified=all(s.get('execution_qualified',True) for s in json.loads(getattr(result,'steps_report_json','[]') or '[]'))
                if not result.success:self.fail('Plan failed: '+result.message,plan_failed=True);return
                if not run['execute']:self.notice.setText(f"Preview ready for part {run['part']} of {len(run['parts'])}: {result.message} Nothing moved.");self.run=None;return
                if not qualified:self.fail('Plan is preview-only (not qualified for execution): '+result.message,plan_failed=True);return
                n,total=run['part'],len(run['parts']);run['stage']='executing';self.notice.setText(f'Drawing part {n} of {total}…')
                self.execution.send_goal_async(ExecutePlan.Goal(plan_id=result.plan_id,hardware_confirmed=self.hardware()),
                    feedback_callback=lambda m:self.progress.setValue(int(m.feedback.progress*100))).add_done_callback(self.accepted)
            except Exception as error:self.fail(str(error),plan_failed=True)
        def accepted(self,future):
            run=self.run
            if not run:return
            try:
                self.goal=future.result()
                if not self.goal.accepted:self.fail('The robot refused the plan (expired or changed); draw again',plan_failed=True);return
                run['reporter'].event('executing',f"Drawing part {run['part']} of {len(run['parts'])}",run['part']);self.goal.get_result_async().add_done_callback(self.finished)
            except Exception as error:self.fail(str(error),plan_failed=True)
        def finished(self,future):
            run=self.run;self.goal=None
            if not run:return
            try:
                result=future.result().result;n,total=run['part'],len(run['parts'])
                if not result.success:self.fail(f'Stopped in part {n} of {total}: '+result.message,stopped=True);return
                if n>=total:
                    run['reporter'].event('completed','All parts drawn',n,progress=1.);self.progress.setValue(100)
                    self.notice.setText(f"*** DONE: “{run['title']}” drawn ({total} part{'s' if total>1 else ''}) at {time.strftime('%H:%M:%S')} ***"+self.report_note(run));self.run=None
                else:
                    run['reporter'].event('awaiting_operator',f'Part {n} of {total} done',n,progress=round(n/total,4));run['part']=n+1;self.plan_part()
            except Exception as error:self.fail(str(error),stopped=True)
            self.refreshed=0.
        def report_note(self,run):
            reporter=run.get('reporter');return (' (website state not recorded: '+reporter.error+')') if reporter and reporter.error else ''
        def fail(self,message,plan_failed=False,stopped=False):
            run=self.run;self.run=None;self.progress.setRange(0,100)
            if run and run.get('reporter'):
                if plan_failed:run['reporter'].event('plan_failed',message,run['part'])
                elif stopped:run['reporter'].event('stopped',message,run['part'])
            self.notice.setText('NOT DRAWN: '+message+(self.report_note(run) if run else ''));self.refreshed=0.
        def stop(self):
            if self.stopper.service_is_ready():self.stopper.call_async(Trigger.Request())
            else:self.notice.setText('Stop service unavailable; use the main window Stop')
            if self.run and self.run.get('stage')!='executing':self.fail('Stopped by the operator before any motion of this part',plan_failed=self.run.get('stage')=='planning')
        def give_up(self):
            r=self.current()
            if self.run or not r:return
            target='skipped' if r['state']=='awaiting_operator' else 'failed' if r['state'] in ('plan_failed','stopped') else None
            if target is None:self.notice.setText('Only a waiting, failed or stopped drawing can be given up.');return
            try:self.inbox.append(r['job_id'],target,'Skipped by the operator' if target=='skipped' else 'Operator gave up');self.notice.setText('Marked as '+target+'.')
            except (OSError,ValueError) as error:self.notice.setText(str(error))
            self.refreshed=0.
        def tick(self):
            self.executor.spin_once(timeout_sec=0);ready=self.ready()
            self.banner.setText(('Robot not connected' if time.monotonic()-self.status_at>1.5 else ('REAL hardware' if self.hardware() else 'MOCK')+' | '+str(self.status.get('stage',''))+(' | '+str(self.status.get('reason')) if self.status.get('reason') else '')))
            self.physical.setVisible(self.hardware());idle=self.run is None;chosen=self.current() is not None
            self.preview_button.setEnabled(ready and idle and chosen);self.draw_button.setEnabled(ready and idle and chosen and (not self.hardware() or self.physical.isChecked()));self.skip_button.setEnabled(idle and chosen);self.table.setEnabled(idle)
            progress=self.status.get('planning_progress') or {}
            if self.run and self.run.get('stage')=='planning' and progress.get('active'):self.notice.setText(f"Planning part {self.run['part']} of {len(self.run['parts'])}: "+progress_text(progress))
            if time.monotonic()-self.refreshed>1.:
                self.refreshed=time.monotonic();self.platform.refresh()
                try:
                    if time.monotonic()-self.status_at<1.5:self.inbox.write_session('hardware' if self.hardware() else 'mock',self.run['job_id'] if self.run and self.run.get('reporter') and self.run['reporter'].enabled else None)
                    self.refresh()
                except Exception as error:self.notice.setText('Inbox: '+str(error))

    main.DrawRunner=DrawRunner
    if getattr(main,'build_only',False):return DrawRunner
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);app=QApplication(sys.argv[:1]);node=rclpy.create_node('pinchy_draw_runner');window=DrawRunner(node);window.show()
    signal.signal(signal.SIGINT,lambda *a:app.quit());signal.signal(signal.SIGTERM,lambda *a:app.quit())
    try:return app.exec_()
    finally:
        window.timer.stop();window.executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def window_class():
    main.build_only=True
    try:return main()
    finally:main.build_only=False


if __name__=='__main__':sys.exit(main())
