#!/usr/bin/python3
"""Inspect mappings without pin writes; optionally configure boot pinmux as root.

Never exports/enables PWM, opens the servo bus, probes I2C or reboots the host.
"""
import argparse,json,os,shutil,subprocess,sys
from datetime import datetime,timezone
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pinchy_grabber'))
from pinchy_grabber.pwm import discover,CONTROLLERS
from force_sensor import discover_bus


def live_pinmux(pin,tree=Path('/proc/device-tree')):
    """Read loaded DT settings; waveform at the physical pin is a separate test."""
    expected='soc_gpio21_ph0' if pin==33 else 'soc_gpio39_pn1'
    node=tree/f'bus@0/pinmux@2430000/exp-header-pinmux/hdr40-pin{pin}'
    try:
        name=(node/'nvidia,pins').read_bytes().rstrip(b'\0').decode()
        function=(node/'nvidia,function').read_bytes().rstrip(b'\0').decode()
        fields={key:int.from_bytes((node/('nvidia,'+key)).read_bytes(),'big') for key in ('gpio-mode','tristate','enable-input')}
        verified=name==expected and function=='gp' and fields=={'gpio-mode':1,'tristate':0,'enable-input':0}
        return dict(verified=verified,source='live device tree',pin=name,function=function,**fields)
    except (OSError,UnicodeError):return dict(verified=False,source='live device tree',reason='No verified custom SFIO output node')


def inspect(pin=33):
    model=Path('/proc/device-tree/model').read_text().rstrip('\0')
    chip=discover(pin);bus=discover_bus();pinmux=live_pinmux(pin)
    return dict(model=model,hardware_pwm=dict(physical_pin=pin,controller=CONTROLLERS[pin],sysfs_chip=str(chip),channel=0,
        export_writable=os.access(chip/'export',os.W_OK),currently_exported=(chip/'pwm0').exists(),pinmux_verified=pinmux['verified'],pinmux=pinmux,physical_waveform_verified=False,
        jetson_io_function='pwm5' if pin==33 else 'pwm1'),
        adc=dict(sda_physical_pin=3,scl_physical_pin=5,power_3v3_physical_pin=1,ground_physical_pin=6,
                 controller='c250000.i2c',bus=bus,device=f'/dev/i2c-{bus}',accessible=os.access(f'/dev/i2c-{bus}',os.R_OK|os.W_OK),address='0x48 (ADDR to GND)'),
        note='Read-only inventory. Live DT pinmux verification is reported above; the physical waveform is unverified; no peripheral was actuated/probed.')


def stage_pwm(jetson,pin,sfio,check_overlay):
    """Use vendor APIs, explicitly selecting SFIO as well as mux function.

    R39 config-by-function calls set_function without changing PinMode.UNUSED.
    Its resulting gpio-mode=0 overlay loads successfully but cannot emit PWM.
    Verify the generated output node before changing the boot menu.
    """
    headers=jetson.get_board_headers()
    if not headers:raise RuntimeError('NVIDIA tool found no headers')
    function='pwm5' if pin==33 else 'pwm1'
    overlays=[]
    for index,header in enumerate(headers):
        if index==0:
            jetson.set_active_header(header)
            if function not in jetson.header.pingroups_available():raise RuntimeError('Requested PWM function is unavailable')
            jetson.header.pingroup_set_state(function,sfio)
            if not jetson.header.pingroup_is_enabled(function):raise RuntimeError('PWM peripheral mode was not selected')
            overlay=jetson.create_dtbo_for_header()
            check_overlay(overlay,pin)
            overlays.append(overlay)
        elif jetson.preconf_pins_avail(header):
            jetson.set_active_header(header);overlays.append(jetson.create_dtbo_for_header())
    return jetson.configure_dt_for_next_boot(overlays)


def check_pwm_overlay(path,pin):
    node=f'/fragment@0/__overlay__/exp-header-pinmux/hdr40-pin{pin}'
    for property_name,expected in [('nvidia,gpio-mode','1'),('nvidia,tristate','0'),('nvidia,enable-input','0')]:
        actual=subprocess.check_output(['fdtget','-t','x',str(path),node,property_name],text=True).strip()
        if actual!=expected:raise RuntimeError(f'Generated PWM overlay has {property_name}={actual}, expected {expected}; boot menu unchanged')


def add_servo_clock_overlay(path,pin):
    """Select 19.2 MHz CLK_M for the 50 Hz servo period on Tegra234.

    IDs from the installed tegra234-clock.h: PWM1=105, PWM5=109, CLK_M=14.
    Keep BPMP as an external symbol fixup, not a hard-coded board phandle.
    Only the selected auxiliary PWM's clock is changed.
    """
    controller=CONTROLLERS[pin].split('.')[0]
    clock_id=109 if pin==33 else 105
    fragment='/fragment@2';node=fragment+'/__overlay__'
    subprocess.run(['fdtput','-p','-c',str(path),node],check=True)
    props=[(fragment,'target-path','s',[f'/bus@0/pwm@{controller}']),
        (node,'assigned-clocks','x',['ffffffff',format(clock_id,'x')]),
        (node,'assigned-clock-parents','x',['ffffffff','e']),
        (node,'assigned-clock-rates','u',['19200000']),
        ('/__fixups__','bpmp','s',[node+':assigned-clocks:0',node+':assigned-clock-parents:0'])]
    for target,key,kind,values in props:
        subprocess.run(['fdtput','-t',kind,str(path),target,key,*values],check=True)
    parent=subprocess.check_output(['fdtget','-t','x',str(path),node,'assigned-clock-parents'],text=True).split()
    if parent!=['ffffffff','e']:raise RuntimeError('PWM CLK_M overlay verification failed')


def prepare_servo_overlay(path,pin):
    check_pwm_overlay(path,pin)
    add_servo_clock_overlay(path,pin)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('command',choices=['inspect','configure-pwm']);p.add_argument('--pin',type=int,choices=CONTROLLERS,default=33);p.add_argument('--out',type=Path)
    args=p.parse_args()
    try:
        state=inspect(args.pin)
        if args.command=='configure-pwm':
            if os.geteuid()!=0:raise PermissionError('Boot pinmux needs sudo: sudo /usr/bin/python3 tools/jetson_peripherals.py configure-pwm --pin '+str(args.pin))
            # NVIDIA's tool manages compatible DT selection and preserves other
            # configured headers. Keep a named boot-menu backup before invoking it.
            path=Path('/boot/extlinux/extlinux.conf');stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
            backup=path.with_name(path.name+'.pinchy-before-pwm-'+stamp);shutil.copy2(path,backup)
            overlay_backups=[]
            for overlay in Path('/boot').glob('jetson-io-*-user-custom.dtbo'):
                destination=overlay.with_name(overlay.name+'.pinchy-before-'+stamp)
                shutil.copy2(overlay,destination);overlay_backups.append(str(destination))
            sys.path.insert(0,'/opt/nvidia/jetson-io')
            from Jetson import board,io
            messages=stage_pwm(board.Board(),args.pin,io.PinMode.SFIO,prepare_servo_overlay)
            state.update(configuration_messages=messages,overlay_backups=overlay_backups,overlay_verified_for_sfio_output=True,pwm_clock_parent='CLK_M (19.2 MHz), supports 50 Hz servo timing')
            state.update(boot_menu_backup=str(backup),reboot_required=True,note='Boot pinmux staged by NVIDIA Jetson-IO. No reboot or PWM command was sent. Reboot only after shutting down physical arm control safely.')
        text=json.dumps(state,indent=2)+'\n';print(text,end='')
        if args.out:args.out.write_text(text)
        return 0
    except Exception as error:print(str(error),file=sys.stderr);return 1


if __name__=='__main__':raise SystemExit(main())
