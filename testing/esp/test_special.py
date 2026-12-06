import json
import logging
import unittest
import subprocess
import random
import re
import debug_backend as dbg
from debug_backend_tests import *


def get_logger():
    """ Returns logger for this module
    """
    return logging.getLogger(__name__)


########################################################################
#                         TESTS IMPLEMENTATION                         #
########################################################################

class DebuggerSpecialTestsImpl:
    """ Special test cases generic for dual and single core modes
    """

    def test_hw_rev(self):
        """
            This test checks that the chip revision read from the target using esptool matches the revision obtained from OpenOCD
        """
        rev = int(self.oocd.cmd_exec("[target current] cget -revision").strip())
        # avoid simultaneous access to UART with SerialReader
        if self.uart_reader:
            self.uart_reader.pause()
        try:
            proc = run_esptool(self.port_names[0], 'chip_id', capture_output=True)
            proc.check_returncode()
        finally:
            if self.uart_reader:
                self.uart_reader.resume()
        match = re.search(r'\(revision v(\d+).(\d+)\)', proc.stdout.decode('UTF-8'))
        rev2 = int(match.group(1)) * 100 + int(match.group(2))
        self.assertEqual(rev, rev2)
        time.sleep(2.0) # some extra time for openocd to recover after hw reset

    def test_mac_cmd(self):
        """
            This test checks that esp_get_mac matches the MAC address reported by esptool.
        """
        mac_hex_output = self.oocd.cmd_exec("esp_get_mac")
        mac_formatted_output = self.oocd.cmd_exec("esp_get_mac format")

        # avoid simultaneous access to UART with SerialReader
        if self.uart_reader:
            self.uart_reader.pause()
        try:
            proc = run_esptool(self.port_names[0], 'read_mac', capture_output=True)
            proc.check_returncode()
        finally:
            if self.uart_reader:
                self.uart_reader.resume()

        output = proc.stdout.decode('UTF-8')
        match = re.search(
            r'(?m)^\s*(?:BASE )?MAC:\s*((?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2})\s*$',
            output)
        self.assertIsNotNone(match, output)
        mac_formatted_expected = match.group(1).lower()
        mac_hex_expected = "0x0000" + mac_formatted_expected.replace(":", "")
        mac_hex_match = re.search(r'(?m)^\s*(0x[0-9a-fA-F]{16})\s*$', mac_hex_output)
        mac_formatted_match = re.search(
            r'(?m)^\s*((?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2})\s*$',
            mac_formatted_output)
        self.assertIsNotNone(mac_hex_match, mac_hex_output)
        self.assertIsNotNone(mac_formatted_match, mac_formatted_output)
        self.assertEqual(mac_hex_match.group(1).lower(), mac_hex_expected)
        self.assertEqual(mac_formatted_match.group(1).lower(), mac_formatted_expected)
        time.sleep(2.0) # allow openocd to recover after esptool reset

    def test_disassemble_simple(self):
        """
            This test checks Capstone-backed 'disassemble' at the current PC.
            1) Verify Capstone is available and the expected ISA name is listed.
            2) Disassemble a few instructions; the first should look like a
               function prologue (Xtensa: entry; RISC-V: stack adjust / save ra).
            3) Remaining instructions should have a valid encoded size
               (Xtensa: 2 or 3 bytes; RISC-V: 2 or 4 bytes).
        """
        self.oocd.cmd_exec("targets %s" % self.oocd.targets()[0])
        arch_list = self.oocd.cmd_exec('disassemble list')
        self.assertNotIn('Capstone library not present', arch_list)
        if testee_info.arch == 'xtensa':
            self.assertIn('xtensa', arch_list)
            expected_mnems = ('entry',)
            expected_sizes = (2, 3)
        else:
            self.assertIn('riscv32', arch_list)
            # cm.push/cm.pop: Zcmp code-size prologues used by ESP-IDF RISC-V
            expected_mnems = ('addi', 'c.addi', 'c.addi16sp', 'sw', 'c.swsp',
                              'sd', 'c.sdsp', 'cm.push', 'cm.pop')
            expected_sizes = (2, 4)

        pc = int(self.gdb.get_reg('pc'))
        out = self.oocd.cmd_exec('disassemble 0x%x 5' % pc)
        get_logger().debug('disassemble:\n%s', out)
        self.assertNotIn('Capstone library not present', out)
        self.assertNotIn('Instruction-set detection not implemented', out)
        self.assertNotIn('not supported by Capstone', out)

        lines = out.strip().splitlines()
        self.assertEqual(len(lines), 5)

        # Capstone print format: "0xADDR  xx xx\tmnemonic[\toperands]"
        mnem = lines[0].split('\t')[1].split()[0]
        self.assertIn(mnem, expected_mnems)
        for ln in lines:
            insn_size = len(ln.split('\t')[0].split()) - 1
            self.assertIn(insn_size, expected_sizes)

    @only_for_chip(['esp32s31'])
    def test_riscv_virt2phys_sv32(self):
        """
            Verify OpenOCD software Sv32 translation against identity accesses.
            Carve page-aligned pages under the halted hart's stack for the page
            tables and a payload page (no chip-specific RAM addresses), map a
            non-identity VA to that payload, then:
              1) write the payload via virt2phys_mode off (identity / physical),
              2) read the same data via the VA with virt2phys_mode sw,
              3) write a different value via the VA with sw,
              4) read it back via off at the physical address.
        """
        tgt = self.oocd.targets()[self.CORES_NUM - 1]
        self.oocd.cmd_exec('targets %s' % tgt)

        # Sv32 walk: satp -> root_table[0] -> second_table[0] -> pa.
        # VA 0 uses entry 0 in both tables, so no VPN bit slicing is needed.
        page_size = 0x1000
        # RISC-V PTE low bits: V=valid, R/W/X=permissions, A=accessed, D=dirty.
        # A non-leaf has only V (points at the next table); a leaf has R/W/X too.
        pte_valid = 0x1
        pte_read = 0x2
        pte_write = 0x4
        pte_exec = 0x8
        pte_accessed = 0x40
        pte_dirty = 0x80
        va = 0
        val_a = 0xA5A5A5A5
        val_b = 0x5A5A5A5A

        sp = self.oocd.get_reg('sp')
        pa = (sp & ~(page_size - 1)) - page_size
        second_table = pa - page_size
        root_table = second_table - page_size

        # Bits[31:10] hold the next PPN; bits[9:0] are the flags above.
        root_entry = ((second_table >> 12) << 10) | pte_valid
        leaf_entry = ((pa >> 12) << 10) | (
            pte_valid | pte_read | pte_write | pte_exec | pte_accessed | pte_dirty)
        self.oocd.cmd_exec('mww 0x%x 0x%x' % (root_table, root_entry))
        self.oocd.cmd_exec('mww 0x%x 0x%x' % (second_table, leaf_entry))

        # Enable Sv32 at root_table; S-mode so OpenOCD uses satp (not bare M-mode).
        self.oocd.set_reg('satp', '0x%x' % ((1 << 31) | (root_table >> 12)))
        dcsr = self.oocd.get_reg('dcsr')
        self.oocd.set_reg('dcsr', '0x%x' % ((dcsr & ~0x3) | 0x1))

        try:
            # Write through identity addressing, read through translated VA.
            self.oocd.cmd_exec('riscv virt2phys_mode off')
            self.oocd.cmd_exec('mww 0x%x 0x%x' % (pa, val_a))
            self.oocd.cmd_exec('riscv virt2phys_mode sw')
            mdw = self.oocd.cmd_exec('mdw 0x%x 1' % va)
            self.assertRegex(mdw, r'(?i)0x0*%x\s*:\s*0*%x' % (va, val_a))

            # Write through translated VA, read back through identity addressing.
            self.oocd.cmd_exec('mww 0x%x 0x%x' % (va, val_b))
            self.oocd.cmd_exec('riscv virt2phys_mode off')
            mdw = self.oocd.cmd_exec('mdw 0x%x 1' % pa)
            self.assertRegex(mdw, r'(?i)0x0*%x\s*:\s*0*%x' % (pa, val_b))
        finally:
            self.oocd.cmd_exec('riscv virt2phys_mode sw')

    def _do_sampling(self, profile_time, options=''):
        self.oocd.cmd_exec("targets %s" % self.oocd.targets()[self.CORES_NUM - 1])
        self.resume_exec()
        self.oocd.cmd_exec(f"profile {profile_time} test_sample.gprof {options}")

        for i in range(profile_time):
            state, _ = self.gdb.get_target_state()
            if state != dbg.TARGET_STATE_RUNNING:
                break
            self.alive_sleep(1)

        orig_elf = self.test_app_cfg.build_app_elf_path()
        patched_elf = orig_elf + '.gprof'
        if not os.path.isfile(patched_elf):
            cmd = [f"{self.toolchain}objcopy", '--rename-section', '.flash.text=.text', orig_elf, patched_elf]
            proc = subprocess.run(cmd, capture_output=True)
            proc.check_returncode()

        cmd = ['gprof', patched_elf, 'test_sample.gprof']
        proc = subprocess.run(cmd, capture_output=True)
        proc.check_returncode()

        get_logger().debug(proc.stdout.decode('UTF-8'))
        lines = proc.stdout.decode('UTF-8').split('\n')
        lines = [x for x in lines if 'sample_func' in x]
        return lines

    def _parse_gprof_line(self, line):
        items = line.split()
        # (percentage of samples, cummulative runtime, runtime spent in the function, function name)
        return (float(items[0]), float(items[1]), float(items[2]), items[3])

    @only_for_arch(['xtensa'])
    def test_sample_simple(self):
        """
            This test checks PC samples captured using OpenOCD's profile commands.
            1) Select appropriate sub-test number on target.
            2) Execute the profile command while the target is running.
            3) Interpret profiled samples using gprof and check results.
            4) For the 5 tested functions, each should have half the number of samples of the previous one.
        """
        profile_time = 10
        self.add_bp('sample_simple_done')
        lines = self._do_sampling(profile_time)

        # Check results
        self.assertEqual(len(lines), 5)
        prev_perc = None
        for i in range(5):
            perc, _, _, f = self._parse_gprof_line(lines[i])
            self.assertEqual(f, f"sample_func{i + 1}")
            if prev_perc is not None:
                self.assertTrue(abs(2 * perc - prev_perc) < 10)
            prev_perc = perc

    @only_for_arch(['xtensa'])
    def test_sample_simple_with_range(self):
        """
            This test checks PC samples captured using OpenOCD's profile commands, with specified range.
            1) Select appropriate sub-test number on target.
            2) Execute the profile command while the target is running.
            3) Interpret profiled samples using gprof and check results.
            4) From the 5 tested functions, only selected 2 should be reported.
        """
        profile_time = 10
        self.add_bp('sample_simple_done')
        start = self.gdb.extract_exec_addr(self.gdb.data_eval_expr('sample_func2'))
        end = self.gdb.extract_exec_addr(self.gdb.data_eval_expr('sample_func4'))
        lines = self._do_sampling(profile_time, f'{start} {end}')

        # Check results
        self.assertEqual(len(lines), 2)
        perc1, _, _, f = self._parse_gprof_line(lines[0])
        self.assertEqual(f, f"sample_func2")
        perc2, _, _, f = self._parse_gprof_line(lines[1])
        self.assertEqual(f, f"sample_func3")
        self.assertTrue(abs(2 * perc2 - perc1) < 10)

    @only_for_arch(['xtensa'])
    def test_sample_large_bucket(self):
        """
            This test checks PC samples captured using OpenOCD's profile commands, in case of bucket overrun.
            The test checks expected sample proportion for two functions with the overrun and without,
            to ensure the overrun is processed correctly.
            1) Select appropriate sub-test number on target.
            2) Execute the profile command while the target is running.
            3) Interpret profiled samples using gprof and check results 
        """
        profile_time = 10
        lines = self._do_sampling(profile_time)

        # Check results
        self.assertEqual(len(lines), 2)
        perc1, _, _, f = self._parse_gprof_line(lines[0])
        self.assertEqual(f, f"sample_func6")
        perc2, _, _, f = self._parse_gprof_line(lines[1])
        self.assertEqual(f, f"sample_func7")
        self.assertTrue(abs(5 * perc2 - perc1) < 10)

    def test_restart_debug_from_crash(self):
        """
            This test checks that debugger can operate correctly after SW reset with stalled CPU.
            1) Select appropriate sub-test number on target.
            2) Resume target, wait for the program to crash (in dual core mode one CPU will be stalled).
            3) Re-start debugging (SW reset, set break to app_main(), resume and wait for the stop).
        """
        # under OOCD panic handler sets BP on instruction which generated the exception and stops execution there
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_SIGTRAP, 'restart_debug_from_crash_task', ['crash'], outmost_func_name='restart_debug_from_crash_task')
        self.prepare_app_for_debugging(self.test_app_cfg.app_off)

    @only_for_arch(['riscv32'])
    def test_panic_stack_protection(self):
        """
            This test checks that OpenOCD stops when stack protection panic happens:
        """
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_SIGTRAP, 'stack_protection_test', ['crash'], outmost_func_name='panic_stack_protection_task')
        self.prepare_app_for_debugging(self.test_app_cfg.app_off)

    def test_panic_cache_error(self):
        """
            This test checks that OpenOCD stops when cache error panic happens:
        """
        self.resume_exec()
        rsn = self.gdb.wait_target_state(dbg.TARGET_STATE_STOPPED, 5)
        self.assertEqual(rsn, dbg.TARGET_STOP_REASON_SIGTRAP)
        self.prepare_app_for_debugging(self.test_app_cfg.app_off)

    def _debug_image(self):
        self.select_sub_test("blink")
        # Filling HW breakpoints slots to make test using SW flash breakpoints
        self.fill_hw_bps(keep_avail=2)
        bps = ['app_main', 'gpio_set_direction', 'gpio_set_level', 'vTaskDelay']
        for f in bps:
            self.add_bp(f)
        # break at gpio_set_direction
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'gpio_set_direction', ['gpio_set_direction'])
        # break at gpio_set_level
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'gpio_set_level', ['gpio_set_level0'])
        # break at vTaskDelay
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'vTaskDelay', ['vTaskDelay0'])
        self.clear_bps()

    def test_debugging_works_after_hw_reset(self):
        """
            This test checks that debugging works after HW reset.
            1) Select appropriate sub-test number on target.
            2) Resume target and wait some time.
            4) Run `esptool.py` to get chip ID and reset target.
            5) Wait some time.
            6) Run simple debug session.
        """
        for port in self.port_names:
            self.select_sub_test("blink")
            self.resume_exec()
            time.sleep(2.0)
            self.esptool_reset(port=port)
            time.sleep(2.0)
            self.stop_exec()
            self.prepare_app_for_debugging(self.test_app_cfg.app_off)
            self._debug_image()

    def _do_test_bp_and_wp_set_by_program(self):
        # breakpoint at 'target_bp_func1' entry
        self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_SIGTRAP, 'target_bp_func1', 'target_bp_func1')
        # watchpoint hit on write var in 'target_bp_func1'
        self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_SIGTRAP, 'target_bp_func1', 'target_wp_var1_1')
        # watchpoint hit on read var in 'target_bp_func1'
        self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_SIGTRAP, 'target_bp_func1', 'target_wp_var1_2')

        # skip for targets not supporting 2 breakpoints + 2 watchpoints at the same time (for RISC-V 4 hardware triggers)
        if testee_info.arch == "xtensa" or self.get_hw_bp_count() >= 4:
            # breakpoint at 'target_bp_func2' entry
            self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_SIGTRAP, 'target_bp_func2', 'target_bp_func2')
            # watchpoint hit on write var in 'target_bp_func2'
            self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_SIGTRAP, 'target_bp_func2', 'target_wp_var2_1')
            # watchpoint hit on read var in 'target_bp_func2'
            self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_SIGTRAP, 'target_bp_func2', 'target_wp_var2_2')

    def test_debugging_works_after_esptool_flash(self):
        """
            This test checks that debugging works after flashing with esptool.
            1) Select appropriate sub-test number on target.
            2) Resume target and wait some time.
            4) Run `esptool.py` to re-flash the application.
            5) Wait some time.
            6) Run simple debug session.
        """
        self.select_sub_test("blink")
        self.resume_exec()
        time.sleep(2.0)
        with open(os.path.join(self.test_app_cfg.build_bins_dir(), 'flasher_args.json'), 'rb') as f:
            args = json.load(f)
            # replace all arguments with'-' with '_', for compatibility with both esptool v4/v5
            flasher_args = [x.replace('-','_').replace('__','--') for x in args['write_flash_args']]
            for addr, bin in args['flash_files'].items():
                flasher_args += [addr, bin]
        for port in self.port_names:
            # avoid simultaneous access to UART with SerialReader
            if self.uart_reader:
                self.uart_reader.pause()
            try:
                proc = run_esptool(port, 'write_flash', *flasher_args,
                                   cwd=self.test_app_cfg.build_bins_dir())
                proc.check_returncode()
            finally:
                if self.uart_reader:
                    self.uart_reader.resume()
            time.sleep(2.0)
            self.stop_exec()
            self.prepare_app_for_debugging(self.test_app_cfg.app_off)
            self._debug_image()

    def test_bp_and_wp_set_by_program(self):
        """
            This test checks that breakpoints and watchpoints set by program on target work.
            1) Select appropriate sub-test number on target.
            2) Resume target, wait for the program to hit breakpoints.
        """
        self._do_test_bp_and_wp_set_by_program()

    def test_wp_reconfigure_by_program(self):
        """
            This test checks that watchpoints can be reconfigured by target w/o removing them.
            1) Select appropriate sub-test number on target.
            2) Resume target, wait for the program to hit breakpoints.
        """
        self._do_test_bp_and_wp_set_by_program()

    def test_exception(self):
        """
        This test checks that expected exception cause string equal to the OpenOCD output.
        """
        bps = ["exception_bp_1", "exception_bp_2", "exception_bp_3"]
        if testee_info.arch == "xtensa":
            bps.append("exception_bp_4");
            sub_tests = ["illegal_instruction", "load_prohibited", "store_prohibited", "divide_by_zero"]
            expected_strings = ["Halt cause (0) - (Illegal instruction)",
                            "Halt cause (28) - (Load prohibited)",
                            "Halt cause (29) - (Store prohibited)",
                            "Halt cause (6) - (Integer divide by zero)"]
        else: 
            sub_tests = ["illegal_instruction", "load_access_fault", "store_access_fault"]
            expected_strings = ["Halt cause (2) - (Illegal Instruction)",
                                "Halt cause (5) - (PMP Load access fault)",
                                "Halt cause (7) - (PMP Store access fault)"]

        if testee_info.arch == "xtensa":
            bps.append("exception_bp_5")
            bps.append("exception_bp_6")
            sub_tests.append("pseudo_debug")
            sub_tests.append("pseudo_coprocessor")
            expected_strings.append("Halt cause (Unhandled debug exception)")
            expected_strings.append("Halt cause (Coprocessor exception)")

        bps.append("assert_failure_bp")
        sub_tests.append("assert_failure")
        expected_strings.append("Halt cause \(assert failed: assert_failure_ex_task special_tests.c:[^\n]+\)")

        bps.append("abort_bp")
        sub_tests.append("abort")
        expected_strings.append("Halt cause \(abort\(\) was called at PC 0x[0-9a-fA-F]+ on core [0-9]+\)")

        for i in range (len(bps)):
            self.add_bp(bps[i])
            self.select_sub_test(self.id() + '_' + sub_tests[i])
            self.resume_exec()
            rsn = self.gdb.wait_target_state(dbg.TARGET_STATE_STOPPED, 5)
            self.assertEqual(rsn, dbg.TARGET_STOP_REASON_BP)
            old_pc = self.gdb.get_reg('pc')
            faddr = self.gdb.extract_exec_addr(self.gdb.data_eval_expr('&%s' % bps[i]))
            self.assertEqual(old_pc, faddr)
            self.clear_bps()
            target_output = ''
            def _target_stream_handler(type, stream, payload):
                nonlocal target_output
                target_output += payload
            self.gdb.stream_handler_add('target', _target_stream_handler)

            try:
                self.resume_exec()
                rsn = self.gdb.wait_target_state(dbg.TARGET_STATE_STOPPED , 5)
                self.assertTrue(rsn == dbg.TARGET_STATE_STOPPED or rsn == dbg.TARGET_STOP_REASON_SIGTRAP)

                self.step() # Without step OpenOCD may not print the exception cause
            finally:
                self.gdb.stream_handler_remove('target', _target_stream_handler)

            if any(word in sub_tests[i] for word in ["assert", "abort"]):
				# On assert and abort panics, file line numbers or PC value can be vary.
                # Therefore, we will use regex pattern for the matching expected strings.
                pattern = re.compile(expected_strings[i])
                if testee_info.arch == "riscv32":
                    # On RISC-V, when the SIGTRAP signal is received from GDB, there is no corresponding MI response from the target.
                    # As a result, the OpenOCD output is not visible in the gdb logs.
                    # Therefore, we will need to search for the expected strings in the telnet console output instead.
                    target_output = self.oocd._tn.read_very_eager().decode('UTF-8')
                match = re.search(pattern, target_output)
                self.assertTrue(match)
            else:
                self.assertTrue(expected_strings[i] in target_output)
            self.gdb.target_reset()
            self.add_bp('app_main')
            self.run_to_bp(dbg.TARGET_STOP_REASON_BP, 'app_main')

    @only_for_chip(['esp32h4'])
    def test_dsp_registers(self):
        core_id = self.CORES_NUM - 1
        _, threads_info = self.gdb.get_thread_info()
        for t in threads_info:
            if f'Running @CPU{core_id}' in t['details']:
                self.gdb.set_thread(int(t['id'], 10))
                break
        a0 = 0x40810000 # address in RAM
        a1 = random.getrandbits(32)
        a2 = random.getrandbits(32)
        a3 = random.getrandbits(32)
        sar = random.randint(0, 32) # 6 bit but clamped at 32 max value
        xacc_l = random.getrandbits(32)
        xacc_h = random.getrandbits(32)
        self.gdb.set_reg('a0', a0)
        self.gdb.set_reg('a1', a1)
        self.gdb.set_reg('a2', a2)
        self.gdb.set_reg('a3', a3)
        self.gdb.set_reg('xacc_l', xacc_l)
        self.gdb.set_reg('xacc_h', xacc_h)
        self.gdb.set_reg('sar', sar)
        self.gdb.set_reg('dsp_state', 1)
        self.oocd.cmd_exec(f'{self.oocd.targets()[core_id]} riscv exec_progbuf 0x6cb5765b') # esp.msus16x2.st a0,a1,a2,a3
        self.gdb.console_cmd_run('flushregs')
        self.assertEqual(self.gdb.get_reg('a0'), a0 + 4)
        val = int(self.oocd.cmd_exec(f'mdw {a0}').split()[1], 16)
        self.assertEqual(a2, val)
        def signed16(x):
            x &= 0xffff
            return x - 0x10000 if x & 0x8000 else x
        xacc = xacc_l + (xacc_h << 32) - ((signed16(a1 >> 16) * signed16(a3 >> 16)) >> sar) - ((signed16(a1) * signed16(a3)) >> sar)
        x1 = self.gdb.get_reg('xacc_l')
        x2 = self.gdb.get_reg('xacc_h')
        if x1 < 0:
            x1 = 0x100000000 + x1
        if x2 < 0:
            x2 = 0x100000000 + x2
        self.assertEqual(x1, xacc & 0xffffffff)
        self.assertEqual(x2, xacc >> 32)

    @only_for_chip(['esp32p4', 'esp32s3', 'esp32s31'])
    def test_pie_registers(self):
        """
            This test checks that PIE registers are accessed correctly.
            1) Select appropriate sub-test number on target.
            2) Check expected value of registers set by program after a PIE multiplication instruction executes.
            3) Set new register values from debugger.
            4) Check again after a PIE multiplication instruction executes, that the registers were updated correctly.
        """
        def int128_to_v8_int16(n):
            return [(n >> (16 * i)) & 0xFFFF for i in reversed(range(8))]

        def int160_to_v4_int40(n):
            return [(n >> (40 * i)) & 0xFFFFFFFFFF for i in reversed(range(4))]

        reg_len = 128
        if testee_info.arch == "xtensa":
            def get_qacc():
                return int160_to_v4_int40(self.gdb.get_reg('qacc_h')) + int160_to_v4_int40(self.gdb.get_reg('qacc_l'))

            def clear_qacc():
                self.gdb.set_reg('qacc_h', '0')
                self.gdb.set_reg('qacc_l', '0')
                self.assertEqual(sum(get_qacc()), 0)

            def set_q_reg(name, val):
                # GDB cannot assign a 128-bit scalar literal directly; build it from two 64-bit halves.
                lo = val & ((1 << 64) - 1)
                hi = (val >> 64) & ((1 << 64) - 1)
                self.gdb.set_reg(name, f'((typeof(${name})){lo:#x}) | (((typeof(${name})){hi:#x}) << 64)')
                self.gdb.console_cmd_run('flushregs')
                self.assertEqual(self.gdb.get_reg(name), val)

            def set_q0(val):
                set_q_reg('q0', val)

            def set_q1(val):
                set_q_reg('q1', val)
        else:
            def get_qacc():
                qacc = self.gdb.get_reg('qacc_l_l.v2_int64') + self.gdb.get_reg('qacc_l_h.v2_int64') \
                    + self.gdb.get_reg('qacc_h_l.v2_int64') + self.gdb.get_reg('qacc_h_h.v2_int64')
                return list(reversed(qacc))

            def clear_qacc():
                self.gdb.set_reg('qacc_l_l.uint128', '0')
                self.gdb.set_reg('qacc_l_h.uint128', '0')
                self.gdb.set_reg('qacc_h_l.uint128', '0')
                self.gdb.set_reg('qacc_h_h.uint128', '0')
                self.assertEqual(sum(get_qacc()), 0)

            def set_q0(val):
                hex_str = format(val,'032x')
                self.gdb.set_reg('q0.v2_int64', '{0x' + hex_str[16:] + ', 0x' + hex_str[:16] + '}')
                self.assertEqual(self.gdb.get_reg('q0.uint128'), val)

            def set_q1(val):
                hex_str = format(val,'032x')
                self.gdb.set_reg('q1.v2_int64', '{0x' + hex_str[16:] + ', 0x' + hex_str[:16] + '}')
                self.assertEqual(self.gdb.get_reg('q1.uint128'), val)


        def check_mul(src1, src2):
            src_vec1 = int128_to_v8_int16(src1)
            src_vec2 = int128_to_v8_int16(src2)
            qacc = get_qacc()
            for i in range(8):
                self.assertEqual(src_vec1[i] * src_vec2[i], qacc[i])

        self.add_bp('pie_multiply')
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'pie_multiply', ['pie_multiply'], outmost_func_name='pie_registers_task')

        # Multiply with q0, q1 set by program ({0, 1, 2, ...}, {4, 5, 6, ...})
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'pie_multiply', ['pie_multiply'], outmost_func_name='pie_registers_task')
        check_mul(0x70006000500040003000200010000, 0xf000e000d000c000b000a00090008)

        a = random.getrandbits(reg_len)
        b = random.getrandbits(reg_len)
        set_q0(a)
        set_q1(b)
        clear_qacc()

        # Move breakpoint to make sure we dont hit again after handling coproc-disabled interrupt
        self.clear_bps()
        self.add_bp('pie_disable')

        # Multiply random numbers set from debugger
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'pie_disable', ['pie_disable'], outmost_func_name='pie_registers_task')
        check_mul(a, b)

    def _check_target_running(self):
        targets = self.oocd.targets()
        for i in range(self.CORES_NUM):
            state = self.oocd.target_state(targets[i])
            self.assertEqual(state, 'running')

    def test_cores_states_after_esptool_connection(self):
        """
            This test checks that cores are in running or halted state after esptool connection.
            1) Select appropriate sub-test number on target.
            2) Resume target and wait some time.
            3) Check that all targets are in state 'running'.
            4) Run `esptool.py` to get chip ID and reset target.
            5) Wait some time.
            6) Check that all targets are in state 'running'.
        """
        self.select_sub_test("blink")
        self.resume_exec()
        time.sleep(2.0)
        self._check_target_running()
        for port in self.port_names:
            self.esptool_reset(port=port)
            time.sleep(2.0)
            self._check_target_running()
            self.stop_exec()
            self.esptool_reset(port=port)
            time.sleep(2.0)
            self._check_target_running()

    def test_no_halt_in_download_mode(self):
        """
            This test checks that OpenOCD does not halt the target, after esptool resets
            the chip into download mode.
            1) Resume execution and check that the first target is running.
            2) Run esptool chip_id with --after no_reset, so the chip stays in download mode.
            3) Xtensa: check that no reset cause was logged.
            4) RISC-V: check that the dcsr ebreak bits are still clear.
            5) Reset the chip with esptool to boot from flash again for the following tests.
        """
        # dcsr.ebreakm | dcsr.ebreaks | dcsr.ebreaku, set by OpenOCD in set_dcsr_config()
        dcsr_ebreak_mask = 0x8000 | 0x2000 | 0x1000
        first_target = self.oocd.targets()[0]

        self.select_sub_test("blink")
        self.resume_exec()
        time.sleep(1.0)
        self.assertEqual(self.oocd.target_state(first_target), 'running')

        # drop telnet log collected so far, only the esptool reset is of interest
        self.oocd.consume_output()
        if self.uart_reader:
            self.uart_reader.pause()
        try:
            proc = run_esptool(self.port_names[0], '--after', 'no_reset', 'chip_id')
            proc.check_returncode()
        finally:
            if self.uart_reader:
                self.uart_reader.resume()
        time.sleep(1.0)

        try:
            self.assertEqual(self.oocd.target_state(first_target), 'running')
            if testee_info.arch == 'xtensa':
                oocd_output = self.oocd._tn.read_very_eager().decode('UTF-8')
                self.assertNotIn('Reset cause', oocd_output)
            self.oocd.cmd_exec('halt')
            self.assertEqual(self.oocd.target_state(first_target), 'halted')
            if testee_info.arch == 'riscv32':
                dcsr = self.oocd.get_reg('dcsr')
                self.assertEqual(dcsr & dcsr_ebreak_mask, 0)
        finally:
            self.esptool_reset()
            time.sleep(2.0)

    def test_cores_states_after_reset(self):
        """
            This test checks execution after reset run.
            1) Pre-select appropriate sub-test to run after reset.
            2) Reset target and wait some time.
            3) Check that all targets are in state 'running'.
            4) Check that program is running by hitting breakpoints in the code.
        """
        self.pre_select_sub_test('blink')
        self.gdb.target_reset(action='run')
        time.sleep(3)
        self._check_target_running()
        self.gdb.exec_interrupt()
        bps = ['gpio_set_level', 'vTaskDelay']
        for f in bps:
            self.add_bp(f)
            self.run_to_bp_and_check_basic(dbg.TARGET_STOP_REASON_BP, f, run_bt=False)

    @only_for_chip(['esp32c6', 'esp32h2'])
    def test_debugging_works_after_sysbus_access_in_reset(self):
        """
            This test checks that debugging works after a system bus access made while the chip is held in reset
            1) Select appropriate sub-test number on target and resume it.
            2) In one Tcl command, assert dmcontrol.ndmreset, read a variable, read dmcontrol back,
               deassert ndmreset and read the variable again.
            3) Check that the read in reset timed out, that ndmreset was still set after it and that
               the read right after the release worked.
            4) Check that all targets are running, and that memory reads work while running and halted.
        """
        dmcontrol = 0x10
        ndmreset = 0x2
        self.select_sub_test('blink')
        self.resume_exec()
        time.sleep(1.0)
        addr = int(self.gdb.data_eval_expr('&s_count1').split()[0], 16)
        read_cmd = f'read_memory 0x{addr:x} 32 1'
        # dmcontrol is read back first, so the hart selection OpenOCD keeps for the debug module stays valid.
        # The readback is caught, so ndmreset is always deasserted.
        out = self.oocd.cmd_exec(
            f'set dmc [riscv dmi_read {dmcontrol:#x}]; '
            f'riscv dmi_write {dmcontrol:#x} [expr {{$dmc | {ndmreset:#x}}}]; '
            f'catch {{{read_cmd}}}; '
            'set held -1; '
            f'catch {{set held [expr {{([riscv dmi_read {dmcontrol:#x}] & {ndmreset:#x}) != 0}}]}}; '
            f'riscv dmi_write {dmcontrol:#x} [expr {{$dmc & ~{ndmreset:#x}}}]; '
            f'set rc [catch {{{read_cmd}}}]; '
            'echo "reset_held=$held post_read_rc=$rc"')
        self.assertIn('waiting for sbbusy to go low', out)
        # Recovering the system bus must not release the reset
        self.assertIn('reset_held=1 post_read_rc=0', out)
        # The target polls see the reset
        time.sleep(1.0)
        self._check_target_running()
        self.assertEqual(self.oocd.tcl_cmd_exec(f'catch {{{read_cmd}}}'), '0')
        self.stop_exec()
        self.assertEqual(self.oocd.tcl_cmd_exec(f'catch {{{read_cmd}}}'), '0')
        self.resume_exec()

@only_for_chip(["esp32", "esp32s2", "esp32s3", "esp32c5", "esp32c61", "esp32p4", "esp32h4", "esp32s31"])
class PsramTestsImpl:
    """ PSRAM specific test cases generic for dual and single core modes
    """
    def setUp(self):
        pass

    def tearDown(self):
        pass

    def test_psram_with_flash_breakpoints(self):
        """
            This test checks that PSRAM memory contents are not corrupted when using flash SW breakpoints.
            1) Select appropriate sub-test number on target.
            2) Resume target, wait for the program to stop at the places where we set breakpoints.
            3) Target program checks PSRAM memory contents and calls 'assert()' in case of error,
            so test expects propgram to be stopped on breakpoints only. Stop at the call to 'assert()' is a failure.
        """
        # Filling HW breakpoints slots to make test using SW flash breakpoints
        self.fill_hw_bps(keep_avail=2)
        # 2 HW breaks + 1 flash SW break + RAM SW break
        bps = ['app_main', 'gpio_set_direction', 'gpio_set_level', 'vTaskDelay']
        for f in bps:
            self.add_bp(f)
        self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'gpio_set_direction', ['gpio_set_direction'], outmost_func_name='psram_with_flash_breakpoints_task')
        for i in range(10):
            # break at gpio_set_level
            self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'gpio_set_level', ['gpio_set_level%d' % (i % 2)], outmost_func_name='psram_with_flash_breakpoints_task')
            # break at vTaskDelay
            self.run_to_bp_and_check(dbg.TARGET_STOP_REASON_BP, 'vTaskDelay', ['vTaskDelay%d' % (i % 2)], outmost_func_name='psram_with_flash_breakpoints_task')

    def test_psram_with_flash_breakpoints_gh264(self):
        """
            GH issue reported for ESP32-S3. See https://github.com/espressif/openocd-esp32/issues/264
            This test checks that PSRAM memory contents are not corrupted when using flash SW breakpoints.
            1) Select appropriate sub-test number on target.
            2) Resume target, wait for the program to stop at the places where we set breakpoints.
            3) Target program checks PSRAM memory contents and calls 'assert()' in case of error,
            so test expects propgram to be stopped on breakpoints only. Stop at the call to 'assert()' is a failure.
        """
        # Filling HW breakpoints slots to make test using SW flash breakpoints
        self.fill_hw_bps(keep_avail=2)
        # 2 HW breaks + 1 flash SW break + RAM SW break
        bps = ['app_main', 'gh264_psram_check_bp_1', 'gh264_psram_check_bp_2', 'gh264_psram_check_bp_3']
        for f in bps:
            self.add_bp(f)
        for i in range(3):
            self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_BP, 'gh264_psram_check_task', 'gh264_psram_check_1')
            self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_BP, 'gh264_psram_check_task', 'gh264_psram_check_2')
            self.run_to_bp_and_check_location(dbg.TARGET_STOP_REASON_BP, 'gh264_psram_check_task', 'gh264_psram_check_3')

########################################################################
#              TESTS DEFINITION WITH SPECIAL TESTS                     #
########################################################################

class DebuggerSpecialTestsDual(DebuggerGenericTestAppTestsDual, DebuggerSpecialTestsImpl):
    """ Test cases for dual core mode
    """
    pass


class DebuggerSpecialTestsSingle(DebuggerGenericTestAppTestsSingle, DebuggerSpecialTestsImpl):
    """ Test cases for single core mode
    """

    @skip_for_chip(['esp32s31'], "not applicable")
    def test_pie_registers(self):
        super(DebuggerGenericTestAppTestsSingle, self).test_pie_registers()

    def test_gdb_regs_mapping(self):
        """
            This test checks that GDB and OpenOCD has identical registers mapping.
            1) Cycles over registers and assigns them specific values using OpenOCD command
            2) Uses GDB command to check that registers have expected values
        """
        regs = self.gdb.get_reg_names()
        ocd_regs = [x.split()[1] for x in self.oocd.cmd_exec("reg").strip().split('\n')]
        i = 0

        # GDB sets registers in current thread, here we assume that it always belongs to CPU0
        # select CPU0 as current target in OpenOCD for multi-core chips
        targets = self.oocd.targets()
        if len(targets) > 1:
            for t in targets:
                if t.endswith('.cpu0'):
                    self.gdb.monitor_run('targets %s' % t, output_type='stdout')
                    break

        def set_reg_and_check(reg, val):
            if val is not None:
                self.oocd.set_reg(reg, val)
            ocd_val = self.oocd.get_reg(reg)
            ocd_val2 = self.oocd.get_reg(reg)

            self.gdb.console_cmd_run('flushregs')

            val = self.gdb.get_reg_values(fmt='u',reg_no=[regs.index(reg)])[0]['value']
            try:
                gdb_val = int(val)
            except ValueError:
                # in case of vector, last element in the union should be an integer
                gdb_val = int(val.split()[-1][:-1])

            if ocd_val == val:
                # general purpose registers can be written with any value, and expected to contain the same
                # value when read back, does not hold for control and status registers
                get_logger().debug("Check reg value '%s': %d == %d", reg, val, gdb_val)
                self.assertEqual(val, gdb_val)
            elif ocd_val == ocd_val2:
                # if the register value doesnt change, we can expect matching values read using OpenOCD and GDB.
                # for counter like registers we can only check that the read does not fail (implicitly, no error)
                get_logger().debug("Check reg value '%s': %d == %d", reg, ocd_val, gdb_val)
                self.assertEqual(ocd_val, gdb_val)

        for reg in regs:
            if len(reg) == 0:
                continue

            if testee_info.arch == "xtensa" and (reg not in ocd_regs or reg in [f'a{i}' for i in range(16)]):
                continue

            # slow counters are not suitable for this test
            if reg == "timeh":
                continue

            if reg in ['mexstatus', 'priv']:
                # these registers are not safe to write
                set_reg_and_check(reg, None)
                continue

            if reg in ['dscratch0', 'dscratch1']:
                # need not retain value between abstract commands
                continue

            if reg in ['pc', 'dpc']:
                # set to reasonable value, because GDB tries to read memory @ pc
                set_reg_and_check(reg, 0x40000400)
                continue

            if reg == 'q0' and testee_info.chip == 'esp32s31':
                # pie registers are only accessible from cpu1 on esp32s31
                break

            set_reg_and_check(reg, 0)
            set_reg_and_check(reg, 0xffffffff)
            set_reg_and_check(reg, i)
            i += 1

        # reset chip to clear all changes in regs, otherwise the next test can fail
        self.gdb.target_reset()


class PsramTestAppTestsDual(DebuggerGenericTestAppTests):
    """ Base class to run tests which use PSRAM test app in dual core mode
    """

    def __init__(self, methodName='runTest'):
        super(PsramTestAppTestsDual, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'psram_dual')
        self.test_app_cfg.build_dir = os.path.join('builds', 'psram_dual')


class PsramTestAppTestsSingle(DebuggerGenericTestAppTests):
    """ Base class to run tests which use PSRAM test app in single core mode
    """

    def __init__(self, methodName='runTest'):
        super(PsramTestAppTestsSingle, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'psram_single')
        self.test_app_cfg.build_dir = os.path.join('builds', 'psram_single')

class PsramTestsDual(PsramTestAppTestsDual, PsramTestsImpl):
    """ Test cases via GDB in dual core mode
    """
    def setUp(self):
        PsramTestAppTestsDual.setUp(self)
        PsramTestsImpl.setUp(self)

    def tearDown(self):
        PsramTestAppTestsDual.tearDown(self)
        PsramTestsImpl.tearDown(self)

class PsramTestsSingle(PsramTestAppTestsSingle, PsramTestsImpl):
    """ Test cases via GDB in single core mode
    """
    def setUp(self):
        PsramTestAppTestsSingle.setUp(self)
        PsramTestsImpl.setUp(self)

    def tearDown(self):
        PsramTestAppTestsSingle.tearDown(self)
        PsramTestsImpl.tearDown(self)

class PsramTestAppTestsDualOct(DebuggerGenericTestAppTests):
    """ Dual-core app: octal PSRAM mode, quad flash
    """

    def __init__(self, methodName='runTest'):
        super(PsramTestAppTestsDualOct, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'psram_dual_oct')
        self.test_app_cfg.build_dir = os.path.join('builds', 'psram_dual_oct')


class PsramTestAppTestsSingleOct(DebuggerGenericTestAppTests):
    """ Single-core app: octal PSRAM mode, quad flash
    """

    def __init__(self, methodName='runTest'):
        super(PsramTestAppTestsSingleOct, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'psram_single_oct')
        self.test_app_cfg.build_dir = os.path.join('builds', 'psram_single_oct')

@only_for_chip(["esp32s3"])
class PsramTestsDualOct(PsramTestAppTestsDualOct, PsramTestsImpl):
    """ Flash-BP tests for the S3 USJ runner (octal PSRAM + quad flash).
    """
    def setUp(self):
        PsramTestAppTestsDualOct.setUp(self)
        PsramTestsImpl.setUp(self)

    def tearDown(self):
        PsramTestAppTestsDualOct.tearDown(self)
        PsramTestsImpl.tearDown(self)

@only_for_chip(["esp32s3"])
class PsramTestsSingleOct(PsramTestAppTestsSingleOct, PsramTestsImpl):
    """ Flash-BP tests for the S3 USJ runner (octal PSRAM + quad flash).
    """
    def setUp(self):
        PsramTestAppTestsSingleOct.setUp(self)
        PsramTestsImpl.setUp(self)

    def tearDown(self):
        PsramTestAppTestsSingleOct.tearDown(self)
        PsramTestsImpl.tearDown(self)

class PsramTestAppTestsDual32MB(DebuggerGenericTestAppTests):
    """ Base class to run tests which use PSRAM test app in dual core mode
    """

    def __init__(self, methodName='runTest'):
        super(PsramTestAppTestsDual32MB, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'psram_dual_32MB')
        self.test_app_cfg.build_dir = os.path.join('builds', 'psram_dual_32MB')


class PsramTestAppTestsSingle32MB(DebuggerGenericTestAppTests):
    """ Base class to run tests which use PSRAM test app in single core mode
    """

    def __init__(self, methodName='runTest'):
        super(PsramTestAppTestsSingle32MB, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'psram_single_32MB')
        self.test_app_cfg.build_dir = os.path.join('builds', 'psram_single_32MB')

@only_for_chip(["esp32s3", "esp32p4", "esp32s31"])
class PsramTestsDual32MB(PsramTestAppTestsDual32MB, PsramTestsImpl):
    """ Test cases via GDB in dual core mode
    """
    def setUp(self):
        PsramTestAppTestsDual32MB.setUp(self)
        PsramTestsImpl.setUp(self)

    def tearDown(self):
        PsramTestAppTestsDual32MB.tearDown(self)
        PsramTestsImpl.tearDown(self)

@only_for_chip(["esp32s3", "esp32p4", 'esp32s31', "esp32c5", "esp32c61"])
class PsramTestsSingle32MB(PsramTestAppTestsSingle32MB, PsramTestsImpl):
    """ Test cases via GDB in single core mode
    """
    def setUp(self):
        PsramTestAppTestsSingle32MB.setUp(self)
        PsramTestsImpl.setUp(self)

    def tearDown(self):
        PsramTestAppTestsSingle32MB.tearDown(self)
        PsramTestsImpl.tearDown(self)
