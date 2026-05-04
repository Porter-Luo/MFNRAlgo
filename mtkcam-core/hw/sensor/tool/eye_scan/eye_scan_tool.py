import subprocess
import threading
import time
import os
import math
import csv
import sys
import argparse
import atexit
import signal
import sys

class EyeScan(object):
    def __init__(self, sensor_idx, sensor_mode, CDR_DELAY_start, CDR_DELAY_end, EQ_OFFSET_start, EQ_OFFSET_end, delay_time):
        self.sensor_idx = sensor_idx
        self.sensor_mode = sensor_mode
        self.CDR_DELAY_start = CDR_DELAY_start
        self.CDR_DELAY_end = CDR_DELAY_end
        self.EQ_OFFSET_start = EQ_OFFSET_start
        self.EQ_OFFSET_end = EQ_OFFSET_end
        self.delay_time = delay_time
        self.sentest_proc = None

    def exit_handler(self):
        print("\n------ STREAM OFF ------\n")
        try:
            self.sentest_proc = subprocess.Popen("adb shell \"sentest_v4l2 " + str(self.sensor_idx) + " "+str(self.sensor_mode)+"\"", shell=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            time.sleep(1)
            self.sentest_proc.stdin.write('\n'.encode('utf-8'))
            outs, errs = self.sentest_proc.communicate()
        except Exception as e:
            pass

        print("\n------ Ending ------\n")


    def input_eye_scan_cmd(self, seninf_path, drv_sensor_idx, cmd_reg_str, val = None):
        if val == None:
            txt = subprocess.getoutput("adb shell \"cd " + seninf_path + "; echo "+ \
                                        "EYE_SCAN " + hex(drv_sensor_idx) + " " + \
                                        cmd_reg_str + \
                                        " > debug_ops ; cat debug_ops\"")
        elif val < 0:
            txt = subprocess.getoutput("adb shell \"cd " + seninf_path + "; echo "+ \
                                            "EYE_SCAN " + hex(drv_sensor_idx) + " " + \
                                            cmd_reg_str + " " + str(val) + \
                                            " > debug_ops ; cat debug_ops\"")
        else:
            txt = subprocess.getoutput("adb shell \"cd " + seninf_path + "; echo "+ \
                                            "EYE_SCAN " + hex(drv_sensor_idx) + " " + \
                                            cmd_reg_str + " " + hex(val) + \
                                            " > debug_ops ; cat debug_ops\"")

        if "[EYE_SCAN SUCCESS]" in txt: return False, txt
        elif "[EYE_SCAN FAIL]" in txt: return True, txt
        else: return True, txt


    def run_scan(self, LOG_EN = False):
        drv_sensor_idx = int(math.log(self.sensor_idx, 2))
        print("Start EYE_SCAN \nsensor_idx=%d drv_sensor_idx=%d" %(self.sensor_idx, drv_sensor_idx) )
        print("sensor mode =", self.sensor_mode)
        print("CDR_DELAY from %d to %d" % (self.CDR_DELAY_start, self.CDR_DELAY_end) )
        print("EQ_OFFSET from %d to %d" % (self.EQ_OFFSET_start, self.EQ_OFFSET_end) )

        path = subprocess.getoutput('adb shell cd /sys/devices/platform/ ; find . -name "*seninf*top" -type d')
        full_path = "/sys/devices/platform/" + path[2:]
        print(full_path)

        # launch camera
        print("\n------ launch camera ------\n")
        self.sentest_proc = subprocess.Popen("adb shell \"sentest_v4l2 " + str(self.sensor_idx) + " "+str(self.sensor_mode)+"\"", shell=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        time.sleep(1)

        # CDR scan
        print("\n------ CDR scan ------\n")

        ret, console_out = self.input_eye_scan_cmd(full_path, drv_sensor_idx, "CDR_DELAY_DPHY_EN")
        if ret or LOG_EN : print(console_out)

        with open('result.csv', 'w', newline='') as csvfile1:
            with open('rg_val.csv', 'w', newline='') as csvfile2:
                writer = csv.writer(csvfile1)
                writer2 = csv.writer(csvfile2)
                first_line = [cdr_delay_val for cdr_delay_val in range(self.CDR_DELAY_start-1, self.CDR_DELAY_end)]
                first_line[0] = 'offset\delay'
                writer.writerow(first_line)
                writer2.writerow(first_line)

        for eq_offset_val in range(self.EQ_OFFSET_start, self.EQ_OFFSET_end+1):
            with open('result.csv', 'a') as csvfile1: csvfile1.write(str(eq_offset_val)+',')
            with open('rg_val.csv', 'a') as csvfile2: csvfile2.write(str(eq_offset_val)+',')
            for cdr_delay_val in range(self.CDR_DELAY_start, self.CDR_DELAY_end+1):
                # set
                ret, console_out = self.input_eye_scan_cmd(full_path, drv_sensor_idx, "CDR_DELAY", val = cdr_delay_val)
                if ret or LOG_EN : print(console_out)
                ret, console_out = self.input_eye_scan_cmd(full_path, drv_sensor_idx, "EQ_OFFSET", val = eq_offset_val)
                if ret or LOG_EN : print(console_out)

                # flush irq status
                ret, console_out = self.input_eye_scan_cmd(full_path, drv_sensor_idx, "FLUSH_CRC_STATUS")
                if ret or LOG_EN : print(console_out)

                time.sleep(self.delay_time)

                # get irq status
                ret, console_out = self.input_eye_scan_cmd(full_path, drv_sensor_idx, "GET_CRC_STATUS")
                if ret or LOG_EN : print(console_out)
                else :
                    irq_status = int(console_out[61:69], 16)
                    with open('rg_val.csv', 'a') as csvfile2: csvfile2.write("0x%8x" % irq_status)
                    if "CORRECT" in console_out:
                        print("CDR_DELAY=0x%x EQ_OFFSET=%d CSIRX_MAC_CSI2_IRQ_STATUS=0x%8x, [CORRECT]" % (cdr_delay_val, eq_offset_val, irq_status))
                        with open('result.csv', 'a') as csvfile1: csvfile1.write("O,")
                    else:
                        print("CDR_DELAY=0x%x EQ_OFFSET=%d CSIRX_MAC_CSI2_IRQ_STATUS=0x%8x, [WRONG]" % (cdr_delay_val, eq_offset_val, irq_status))
                        with open('result.csv', 'a') as csvfile1: csvfile1.write("X,")
            with open('result.csv', 'a') as csvfile1: csvfile1.write("\n")
            with open('rg_val.csv', 'a') as csvfile2: csvfile2.write("\n")




if __name__ == '__main__':
    os.system("adb wait-for-device && adb root")

    parser = argparse.ArgumentParser(description='Camera sensor quality test.', formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--sensor_idx', type = int, default = 1, help="sensor index 1, 2, 4, 8, 16.")
    parser.add_argument('--sensor_mode', type = int, default = 0, help="sensor mode")
    parser.add_argument('--CDR_DELAY_start', type = int, default = 0, help="CDR_DELAY_start")
    parser.add_argument('--CDR_DELAY_end', type = int, default = 31, help="CDR_DELAY_end")
    parser.add_argument('--EQ_OFFSET_start', type = int, default = -31, help="EQ_OFFSET_start")
    parser.add_argument('--EQ_OFFSET_end', type = int, default = 31, help="EQ_OFFSET_end")
    parser.add_argument('--delay_time', type = float , default = 0, help="delay_time")
    args = parser.parse_args()

    try:
        Mytest = EyeScan(args.sensor_idx, args.sensor_mode, args.CDR_DELAY_start, args.CDR_DELAY_end, args.EQ_OFFSET_start, args.EQ_OFFSET_end, args.delay_time)
        Mytest.run_scan()
    finally:
        Mytest.exit_handler()
