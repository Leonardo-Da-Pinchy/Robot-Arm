#!/usr/bin/python3
"""Regression of SFIO boot staging against installed vendor generator. No pins written."""
import importlib.util,tempfile,unittest
from pathlib import Path
from unittest.mock import Mock
from jetson_peripherals import stage_pwm,check_pwm_overlay,prepare_servo_overlay


class PinmuxTests(unittest.TestCase):
    def test_selects_sfio_and_preserves_other_preconfigured_headers(self):
        board=Mock();board.get_board_headers.return_value=['40pin','CSI','M2']
        board.preconf_pins_avail.side_effect=lambda h:h=='M2'
        board.header.pingroups_available.return_value=['pwm5'];board.header.pingroup_is_enabled.return_value=True
        board.create_dtbo_for_header.side_effect=['pwm.dtbo','other.dtbo'];check=Mock()
        stage_pwm(board,33,'SFIO',check)
        board.header.pingroup_set_state.assert_called_once_with('pwm5','SFIO')
        board.header.pingroup_enable.assert_not_called()
        check.assert_called_once_with('pwm.dtbo',33)
        board.configure_dt_for_next_boot.assert_called_once_with(['pwm.dtbo','other.dtbo'])
    def test_bad_generated_overlay_never_updates_boot_menu(self):
        board=Mock();board.get_board_headers.return_value=['40pin'];board.header.pingroups_available.return_value=['pwm5']
        def bad(*args):raise RuntimeError('bad mode')
        with self.assertRaisesRegex(RuntimeError,'bad mode'):stage_pwm(board,33,'SFIO',bad)
        board.configure_dt_for_next_boot.assert_not_called()
    def test_real_vendor_generator_emits_sfio_output_for_unused_pin(self):
        # Real installed generator/template with fake read-only pin state. Only
        # a copied DTBO in a disposable directory is modified by vendor fdt tools.
        import sys
        sys.path.insert(0,'/opt/nvidia/jetson-io')
        from Jetson import board,io
        from Utils import dtc
        with tempfile.TemporaryDirectory() as td:
            jetson=board.Board.__new__(board.Board);jetson.appdir=None;jetson.bootdir=td;jetson.hdr='Jetson 40pin Header'
            jetson.hdtbo='/boot/tegra234-p3767-0000+p3509-a02-hdr40.dtbo'
            name='soc_gpio21_ph0';node='/fragment@0/__overlay__/exp-header-pinmux/hdr40-pin33'
            pins=Mock();pins.nodes={name:{'gp':node}};pins.is_configurable.return_value=True
            header=Mock();header.prefix='hdr40';header.pins=pins;header.pin_is_default.return_value=False;header.pin_is_default_state.return_value=False
            header.pin_get_function.return_value='gp';header.pin_get_node.return_value=node
            header.pin_get_all_nodes.return_value={'gp':node};header.pin_get_state.return_value=io.PinMode.SFIO
            jetson.header=header
            output=jetson.create_dtbo_for_header();prepare_servo_overlay(output,33)
            import subprocess
            base='/boot/dtb/kernel_tegra234-p3768-0000+p3767-0005-nv-super.dtb'
            merged=Path(td)/'merged.dtb'
            subprocess.run(['fdtoverlay','-i',base,'-o',str(merged),output],check=True)
            def prop(node,key):return subprocess.check_output(['fdtget','-t','x',str(merged),node,key],text=True).split()
            parents=prop('/bus@0/pwm@32c0000','assigned-clock-parents')
            clocks=prop('/bus@0/pwm@32c0000','assigned-clocks')
            self.assertEqual(parents[1],'e');self.assertEqual(clocks[1],'6d');self.assertEqual(parents[0],clocks[0])
            self.assertEqual(prop('/bus@0/pwm@32c0000','assigned-clock-rates'),['124f800'])
            # Same generator with UNUSED exactly reproduces the broken CLI state.
            header.pin_get_state.return_value=io.PinMode.UNUSED
            output=jetson.create_dtbo_for_header()
            with self.assertRaisesRegex(RuntimeError,'gpio-mode=0'):check_pwm_overlay(output,33)


if __name__=='__main__':unittest.main()
