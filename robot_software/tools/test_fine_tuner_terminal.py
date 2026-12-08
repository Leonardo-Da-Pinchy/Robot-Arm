"""Real fine-tuner keys/startup/save on a generated PTY motor emulator only."""
import json,os,pty,select,signal,subprocess,tempfile,time,unittest
from pathlib import Path
from test_start_arm import Bus,profile
from calibrate import ROOT

@unittest.skipUnless((ROOT/'.venv/bin/python').exists(),'Servo venv required')
class TerminalFineTuner(unittest.TestCase):
    def test_startup_nudge_save_next_joint_and_finish(self):
        with tempfile.TemporaryDirectory(prefix='pinchy-fine-test-') as folder:
            folder=Path(folder);ready=folder/'ready.json';report=folder/'report.json';initial=folder/'initial.json';initial.write_text(json.dumps({str(i):2058 for i in range(1,7)}));emulator=subprocess.Popen(['/usr/bin/python3',str(ROOT/'tools/servo_bus_emulator.py'),str(ready),str(report),str(initial)],start_new_session=True)
            process=None;master=slave=None;transcript=bytearray();pending=bytearray()
            try:
                deadline=time.monotonic()+10
                while not ready.exists() and time.monotonic()<deadline:time.sleep(.05)
                self.assertTrue(ready.exists());data=profile(Bus());data['port']=json.loads(ready.read_text())['port'];cal=folder/'arm.json';cal.write_text(json.dumps(data));master,slave=pty.openpty()
                process=subprocess.Popen([str(ROOT/'.venv/bin/python'),str(ROOT/'tools/fine_tuner.py'),'--hardware','--plain','--calibration',str(cal),'--domain','230'],stdin=slave,stdout=slave,stderr=slave,start_new_session=True)
                def until(marker):
                    deadline=time.monotonic()+30
                    while marker not in pending and time.monotonic()<deadline and process.poll() is None:
                        if select.select([master],[],[],.1)[0]:
                            try:chunk=os.read(master,8192)
                            except OSError:break
                            transcript.extend(chunk);pending.extend(chunk)
                    self.assertIn(marker,pending,transcript.decode(errors='replace'));index=pending.index(marker)+len(marker);del pending[:index]
                for i in range(1,7):until(f'ID {i}: Enter = ZERO + HOLD'.encode());os.write(master,b'\n')
                until(b'Motor ID 1');os.write(master,b'2\n');until(b'All six joints stay powered.');os.write(master,b'g0.5\n');until(b'Offset:');os.write(master,b'0');until(b'Offset:');os.write(master,b'+');until(b'Offset:');os.write(master,b'\n');until(b'Saved ID 2 at encoder 2049');until(b'Motor ID 1');os.write(master,b'6\n');until(b'All six joints stay powered.');os.write(master,b'\x1b[C');until(b'Offset:');os.write(master,b'\n');until(b'Saved ID 6 at encoder 2049');until(b'Motor ID 1');release_at=time.time();os.write(master,b'\n');process.wait(timeout=12);self.assertEqual(process.returncode,0,transcript.decode(errors='replace'))
                result=json.loads(cal.read_text());self.assertEqual(result['joints']['shoulder_lift']['zero_tick'],2049);self.assertEqual(result['joints']['pen_pitch']['zero_tick'],2049);self.assertFalse(result['calibration_confirmed']);self.assertTrue(cal.with_name('arm.json.bak').exists());backups=list(folder.glob('arm.json.fine-tuner-*.bak'));self.assertEqual(len(backups),1);self.assertEqual(json.loads(backups[0].read_text()),data)
                for name in ('shoulder_pan','elbow_flex','wrist_flex','wrist_roll'):self.assertEqual(result['joints'][name],data['joints'][name])
            finally:
                if process and process.poll() is None:process.send_signal(signal.SIGINT);process.wait(timeout=10)
                if master is not None:os.close(master)
                if slave is not None:os.close(slave)
                emulator.send_signal(signal.SIGINT);emulator.wait(timeout=10)
            recorded=json.loads(report.read_text());self.assertEqual(recorded['eeprom_writes'],0);self.assertTrue(all(v==0 for v in recorded['torque'].values()));self.assertTrue(all(e['time']>=release_at for e in recorded['torque_events'] if e['value']==0));print('PTY emulator: both zero saves passed, other holds remained enabled, no EEPROM writes, release only on finish.',flush=True)
if __name__=='__main__':unittest.main()
