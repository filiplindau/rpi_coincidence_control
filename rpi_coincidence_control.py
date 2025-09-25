"""
Created: 2018-10-12

Control of the photocathode gun coincidence trigger generator FPGA
using a raspberry pi.

@author Filip Lindau
"""
import copy
import os
import sys
import time
import numpy as np
import threading
import logging
from enum import Enum

root = logging.getLogger()
while len(root.handlers):
    root.removeHandler(root.handlers[0])

f = logging.Formatter("%(asctime)s - %(module)s.   %(funcName)s - %(levelname)s - %(message)s")
fh = logging.StreamHandler()
fh.setFormatter(f)
root.addHandler(fh)
root.setLevel(logging.DEBUG)


class GPIODummy(object):
    def __init__(self):
        self.IN = "IN"
        self.OUT = "OUT"
        self.BOARD = "BOARD"
        self.BCM = "BCM"
        self.HIGH = "HIGH"
        self.LOW = "LOW"

    def output(self, pin_list, value_list):
        root.info("Raspberry output pins: {0} to {1}".format(pin_list, value_list))

    def input(self, pin):
        root.info("Raspberry input pin: {0}".format(pin))
        return False

    def setup(self, channel_list, dir_list):
        root.info("Raspberry setup: {0} direction {1}".format(channel_list, dir_list))

    def setmode(self, mode):
        root.info("Raspberry mode: {0}".format(mode))


try:
    import RPi.GPIO as gpio
except ImportError:
    gpio = GPIODummy()


class DataDir(Enum):
    READ = 0
    WRITE = 1
    UNKNOWN = 2


class GpioNumber:
    _gpio_to_board_list = [0, 0, 3, 5, 7, 29, 31, 26, 24, 21,
                           19, 23, 32, 33, 8, 10, 36, 11, 12, 35,
                           38, 40, 15, 23, 18, 22, 37, 13]

    _board_to_gpio_list = [0, 0, 0, 2, 0, 5, 0, 4, 14, 0,
                           15, 17, 18, 27, 0, 22, 23, 0, 24, 10,
                           0, 9, 25, 11, 8, 9, 7, 0, 0, 5,
                           0, 6, 12, 13, 0, 19, 16, 26, 20, 0, 21]

    _chip_str = "BCM2835"

    @staticmethod
    def gpio_to_board(gpio_pins):
        """
        Translate GPIO (BCM) pin numbers to 40 pin connector (board) numbers

        :param gpio_pins: List of GPIO numbers
        :return: List of board numbers
        """
        board_pins = GpioNumber._gpio_to_board_list[gpio_pins]
        return board_pins

    @staticmethod
    def board_to_gpio(board_pins):
        """
        Translate 40 pin connector (board) numbers to GPIO (BCM) pin numbers

        :param board_pins: List of board numbers
        :return: List of GPIO numbers
        """
        gpio_pins = GpioNumber._board_to_gpio_list[board_pins]
        return gpio_pins


class RPiCoincidenceController(object):
    def __init__(self, data_pins=None, mode_pins=[32, 22, 18, 16], strobe_pin=12, strobe_time=0.005,
                 reset_pin=None, done_pin=None, read_pin=None, read_done_pin=None,
                 n_buckets=176, ignore_gpio_errors=False):
        """
        All numbers are in board format, i.e. position on the 40-pin header. GPIO (BCM) numbers are retrieved
        using the appropriate GpioNumber class for the chip in question.

        :param data_pins:
        :param mode_pins:
        :param strobe_pin:
        :param strobe_time:
        :param reset_pin:
        :param done_pin:
        :param read_pin:
        :param read_done_pin:
        :param n_buckets:
        """
        self.pin_dict = dict()
        if data_pins is None:
            self.pin_dict["d0"] = 29
            self.pin_dict["d1"] = 31
            self.pin_dict["d2"] = 33
            self.pin_dict["d3"] = 35
            self.pin_dict["d4"] = 37
            self.pin_dict["d5"] = 40
            self.pin_dict["d6"] = 38
            self.pin_dict["d7"] = 36
        else:
            self.pin_dict["d0"] = int(data_pins[0])
            self.pin_dict["d1"] = int(data_pins[1])
            self.pin_dict["d2"] = int(data_pins[2])
            self.pin_dict["d3"] = int(data_pins[3])
            self.pin_dict["d4"] = int(data_pins[4])
            self.pin_dict["d5"] = int(data_pins[5])
            self.pin_dict["d6"] = int(data_pins[6])
            self.pin_dict["d7"] = int(data_pins[7])

        root.info("Using data pins: {0}".format(self.pin_dict))
        self.pin_dict["mode0"] = mode_pins[0]
        self.pin_dict["mode1"] = mode_pins[1]
        self.pin_dict["mode2"] = mode_pins[2]
        self.pin_dict["mode3"] = mode_pins[3]
        self.pin_dict["strobe"] = strobe_pin
        self.pin_dict["reset"] = reset_pin
        self.pin_dict["done"] = done_pin
        self.pin_dict["read"] = read_pin
        self.pin_dict["read_done"] = read_done_pin

        self.pin_list = list()
        self.pin_list.append(self.pin_dict["d0"])
        self.pin_list.append(self.pin_dict["d1"])
        self.pin_list.append(self.pin_dict["d2"])
        self.pin_list.append(self.pin_dict["d3"])
        self.pin_list.append(self.pin_dict["d4"])
        self.pin_list.append(self.pin_dict["d5"])
        self.pin_list.append(self.pin_dict["d6"])
        self.pin_list.append(self.pin_dict["d7"])
        self.pin_list.append(self.pin_dict["mode0"])
        self.pin_list.append(self.pin_dict["mode1"])
        self.pin_list.append(self.pin_dict["mode2"])
        self.pin_list.append(self.pin_dict["mode3"])
        #self.pin_list.append(self.pin_dict["reset"])
        #self.pin_list.append(self.pin_dict["done"])

        self.mode_dict = dict()
        self.mode_dict["inc_iodelay"] = 0b0001
        self.mode_dict["dec_iodelay"] = 0b0010
        self.mode_dict["outdelay_2hz"] = 0b0011
        self.mode_dict["outdelay_20hz"] = 0b0100
        self.mode_dict["bucket"] = 0b0101
        self.mode_dict["window"] = 0b0110
        self.mode_dict["laser_trig_source"] = 0b0111
        self.mode_dict["ring_rf_source"] = 0b1000
        self.mode_dict["pause_trig"] = 0b1001
        self.mode_dict["outdelay_100hz"] = 0b1010
        self.mode_dict["outdelay_500hz"] = 0b1011
        self.mode_dict["outdelay_diag"] = 0b1100
        self.mode_dict["backevent_enable"] = 0b1101
        self.mode_dict["fillpattern"] = 0b1110

        self.data_pin_list = list()
        self.data_pin_list.append(self.pin_dict["d0"])
        self.data_pin_list.append(self.pin_dict["d1"])
        self.data_pin_list.append(self.pin_dict["d2"])
        self.data_pin_list.append(self.pin_dict["d3"])
        self.data_pin_list.append(self.pin_dict["d4"])
        self.data_pin_list.append(self.pin_dict["d5"])
        self.data_pin_list.append(self.pin_dict["d6"])
        self.data_pin_list.append(self.pin_dict["d7"])

        self.data_dir = DataDir.UNKNOWN

        self.strobe_time = strobe_time
        self.laser_freq = 2998.5e6 / 39
        self.rev_freq = 100e6 / n_buckets
        self.quad_time = 1 / self.rev_freq / 4

        # Generate array of possible delays
        self.delay_bin = np.array([16, 77, 140, 166, 231, 292, 343, 424])
        self.delay_array = list()
        for d in np.arange(256):
            self.delay_array.append((np.unpackbits(np.uint8(d))[::-1] * self.delay_bin).sum())
        self.delay_array = np.array(self.delay_array)

        # Store current offset phase counter
        self.current_phase_counter = 0
        # Average phase advance per count
        self.phase_adv = 23e-12

        self.attr_lock = threading.Lock()
        self.writing_bitfile_flag = False

        success = self.init_gpio()
        if ignore_gpio_errors:
            success = True

        self.target_bucket = 0
        self.n_buckets = n_buckets
        self.window = 0
        self.laser_trig = 0
        self.ring_rf = 0
        self.offset_fine = 0
        self.offset_coarse = 0
        self.outdelay_2hz = 0
        self.outdelay_20hz = 0
        self.outdelay_100hz = 0
        self.outdelay_500hz = 0
        self.outdelay_diag = 0
        self.backevent_enable_flag = False
        self.fillpattern_list = list()
        self.set_bucket(self.target_bucket)
        self.set_window(self.window)
        self.set_offset_fine(self.offset_fine)
        self.set_ring_rf_source("REV_CLOCK")
        self.set_laser_trig("COINCIDENCE")

        self.status_dict = dict()
        self.status_dict["outdelay_linac"] = None
        self.status_dict["outdelay_20hz"] = None
        self.status_dict["outdelay_100hz"] = None
        self.status_dict["outdelay_500hz"] = None
        self.status_dict["outdelay_diag"] = None
        self.status_dict["offset_coarse"] = None
        self.status_dict["offset_fine"] = None
        self.status_dict["status"] = None

        if not success:
            raise SystemError("Init gpio failed")

    def init_gpio(self):
        root.info("Initializing pins to INPUT/OUTPUT")
        gpio.setmode(gpio.BOARD)
        success = True
        for key, value in self.pin_dict.items():
            try:
                gpio.setup(value, gpio.OUT)
                root.info(f"Setup {key} channel {value} completed")
            except ValueError:
                root.error(f"{key} on channel {value} FAILED")
                success = False
        try:
            gpio.setup(self.pin_dict["read_done"], gpio.IN)
        except ValueError:
            root.error("Setting read_done to INPUT failed")
            success = False

        self.data_dir = DataDir.WRITE
        return success

    def _set_data_dir(self, data_dir: DataDir):
        """
        Set data GPIO pins to the correct in/out setting for desired operation.
        This should be called from within a locked context to avoid race conditions.
        :param data_dir: READ/WRITE
        :return:
        """
        if data_dir == self.data_dir:
            root.debug(f"Already in {data_dir} mode")
            return True
        success = True
        gpio_val = gpio.OUT if data_dir == DataDir.WRITE else gpio.IN
        for ind, value in enumerate(self.data_pin_list):
            try:
                gpio.setup(value, gpio_val)
                root.debug(f"Setup {ind} channel {value} completed")
            except ValueError:
                root.error(f"{ind} on channel {value} FAILED")
                success = False

        try:
            if data_dir == DataDir.READ:
                gpio.output(self.pin_dict["read"], 1)
            else:
                gpio.output(self.pin_dict["read"], 0)
        except ValueError:
            success = False
        self.data_dir = data_dir
        return success

    def _write_byte(self, data, mode):
        root.debug("Writing byte {0}, mode {1}".format(data, mode))
        if self.writing_bitfile_flag:
            root.info("Writing bitfile, cannot write to device")
            return
        # data_shift = data
        # output_list = list()
        # for bit in range(8):
        #     output_list.append(data_shift & 1)
        #     data_shift >>= 1

        self._set_data_dir(DataDir.WRITE)
        gpio.output(self.pin_dict["strobe"], 0)

        data_list = list(np.unpackbits(np.uint8(data))[::-1].astype(int))
        mode_list = list(np.unpackbits(np.uint8(mode))[::-1].astype(int))[0:4]
        output_list = [bool(value) for value in data_list + mode_list]
        root.debug("Output: {0}".format(output_list))
        root.debug("Pins: {0}".format(self.pin_list))

        gpio.output(self.pin_list, output_list)
        time.sleep(self.strobe_time)
        gpio.output(self.pin_dict["strobe"], 1)
        time.sleep(self.strobe_time)
        gpio.output(self.pin_dict["strobe"], 0)

    def _write_32bit_delay(self, delay_count, addr):
        with self.attr_lock:
            count = np.uint32(delay_count)
            bytes = [np.uint8(a) for a in count.tobytes("C")]
            root.info(f"Setting addr {addr} outdelay to bytes {bytes}")
            self._write_byte(np.uint8(1), self.mode_dict["pause_trig"])
            time.sleep(0.001)
            for b in bytes:
                self._write_byte(b, addr)
                time.sleep(0.001)

            # Strobe done pin after 4 bytes written
            time.sleep(self.strobe_time)
            gpio.output(self.pin_dict["done"], 1)
            time.sleep(self.strobe_time)
            gpio.output(self.pin_dict["done"], 0)
            time.sleep(self.strobe_time)

            self._write_byte(np.uint8(0), self.mode_dict["pause_trig"])

    def _read_32bit_word(self):
        if self.writing_bitfile_flag:
            root.info("Writing bitfile, cannot read from device")
            return -1

        with self.attr_lock:
            if gpio.input(self.pin_dict["read_done"]):
                return None
            self._set_data_dir(DataDir.READ)
            gpio.output(self.pin_dict["strobe"], 0)
            data_value = 0
            for b in range(4):
                data_byte = 0
                for ind in range(8):
                    data_byte += 2**ind * int(gpio.input(self.data_pin_list[ind]))
                data_value += 2**(8*b) * data_byte
                gpio.output(self.pin_dict["strobe"], 1)
                gpio.output(self.pin_dict["strobe"], 0)
            gpio.output(self.pin_dict["strobe"], 0)
        return data_value

    def _read_32bit_mmap(self):
        if self.writing_bitfile_flag:
            root.info("Writing bitfile, cannot read from device")
            return None

        import mmap
        with open("/dev/gpiomem", "rb") as fd:
            gpio_sel_offset = 0x34
            mm = mmap.mmap(fd.fileno(), 0x10000, prot=mmap.PROT_READ)
            gpio_bank0 = int.from_bytes(mm[gpio_sel_offset:gpio_sel_offset + 4], "little")

        result = 0
        for i, b in enumerate(self.pin_list):
            # extract bit b, put it at position i
            result |= ((gpio_bank0 >> b) & 1) << i
        return result

    def read_status(self):
        for key in self.status_dict.keys():
            if not gpio.input(self.pin_dict["read_done"]):
                value = self._read_32bit_mmap()
            else:
                value = None
            if value is None:
                root.info(f"Read status done at {key}.")
                break
            self.status_dict[key] = value
        try:
            gpio.output(self.pin_dict["read"], 0)
        except ValueError:
            root.error("Could not set read pin output")


    def get_status_read(self):
        """
        Return latest status word read from FPGA.
        :return:
        """
        with self.attr_lock:
            value = self.status_dict["status"]
        return value

    def set_bucket(self, target_bucket):
        root.info("Selecting bucket {0}".format(target_bucket))
        with self.attr_lock:
            offset = target_bucket * 4 + self.offset_coarse
            if offset > self.n_buckets * 4:
                root.error("Target bucket {0} out of range, resulting offset {1}".format(target_bucket, offset))
                raise ValueError("Target bucket {0} out of range, resulting offset {1}".format(target_bucket, offset))
            self.target_bucket = target_bucket
        self._write_32bit_delay(offset, self.mode_dict["bucket"])
        root.info(f"New bucket {self.get_bucket()}")

    def get_bucket(self):
        with self.attr_lock:
            target = self.target_bucket
            root.info(f"Target bucket: {self.target_bucket}")
        return target

    def write_window_raw(self, delay_bin):
        root.info("Writing delay raw number {0}".format(delay_bin))
        with self.attr_lock:
            self._write_byte(delay_bin, self.mode_dict["delay"])

    def set_window(self, delay):
        """
        Set time delay that the coincidence window is open. Only some values are possible,
        this will set the closest valid value by combining these:
        [16, 77, 140, 166, 231, 292, 343, 424] ps
        :param delay: Delay window in ps
        :return:
        """
        ind = np.abs(self.delay_array-delay).argmin()
        delay_min = self.delay_array[ind]
        root.info("Wanted delay {0} ps. Closest possible: {1} ps".format(delay, delay_min))
        with self.attr_lock:
            self._write_byte(ind, self.mode_dict["window"])
            self.window = delay_min

    def get_window(self):
        with self.attr_lock:
            window = self.window
        return window

    def set_laser_trig(self, source="MRF"):
        """
        Set the source of the laser 20 Hz trig. It can be either MRF for normal triggering
        or COINCIDENCE for coincidence triggering.

        :param source: String MRF or COINCIDENCE
        :return:
        """
        with self.attr_lock:
            if "coin" in source.lower():
                root.info("Using COINCIDENCE triggering")
                self.laser_trig = 1
            else:
                # MRF triggering
                root.info("Using MRF triggering")
                self.laser_trig = 0
            self._write_byte(self.laser_trig, self.mode_dict["laser_trig_source"])

    def get_laser_trig(self):
        with self.attr_lock:
            trig = self.laser_trig
        if trig == 0:
            return "MRF"
        else:
            return "COINCIDENCE"

    def set_ring_rf_source(self, source="REV_CLOCK"):
        """
        Set the source of the laser 20 Hz trig. It can be either MRF for normal triggering
        or COINCIDENCE for coincidence triggering.

        :param source: String MRF or COINCIDENCE
        :return:
        """
        with self.attr_lock:
            if "REV" in source.upper():
                root.info("Using REVOLUTION CLOCK ")
                self.ring_rf = 0
            else:
                # 100 MHz only rf
                root.info("Using 100 MHz only")
                self.ring_rf = 1
            self._write_byte(self.ring_rf, self.mode_dict["ring_rf_source"])

    def get_ring_rf_source(self):
        with self.attr_lock:
            ring_rf = self.ring_rf
        if ring_rf == 0:
            return "REV_CLOCK"
        else:
            return "100MHZ"

    def set_offset_fine(self, offset):
        root.info("Setting fine offset (IODelay) to {0}".format(offset))
        with self.attr_lock:
            # See which phase quadrature we should select for coarse phase adjustment:
            # quad_offset = np.uint8(offset // self.quad_time)
            # quad_offset = np.uint8(round(offset / self.quad_time))
            # if quad_offset < 0 or quad_offset > 4:
            #     raise ValueError("Offset out of range")
            # if quad_offset == 4:
            #     quad_offset = 3     # See if we can make it work with 270 deg quadrature anyway
            # # See which phase counter value we need for the fine adjustment:
            # phase_offset_count = np.int((offset - quad_offset * self.quad_time) / self.phase_adv)
            # if abs(phase_offset_count) > 256:
            #     raise ValueError("Offset out of range")
            delta_phase = offset - self.current_phase_counter
            if offset < 0 or offset > 255:
                root.error("Fine offset {0} out of range".format(offset))
                raise ValueError("Fine offset {0} out of range".format(offset))

            # root.debug("Quadrature: {0}".format(quad_offset))
            # root.debug("Phase counter: {0}".format(phase_offset_count))
            root.debug("Phase counter delta: {0}".format(delta_phase))

            # Do the phase write sequence:
            self._write_byte(np.uint8(1), self.mode_dict["pause_trig"])         # Pause trig
            # self._write_byte(np.uint8(offset), self.mode_dict["iodelay"])
            if delta_phase > 0:                                                 # Write inc/dec phase counter
                self._write_byte(np.uint8(delta_phase), self.mode_dict["inc_iodelay"])
            else:
                self._write_byte(np.uint8(-delta_phase), self.mode_dict["dec_iodelay"])
            # self._write_byte(quad_offset, self.mode_dict["quadrature"])         # Write quadrature selector
            self._write_byte(np.uint8(0), self.mode_dict["pause_trig"])         # Turn trig back on
            self.offset_fine = offset
            self.current_phase_counter = offset
            return self.offset_fine

    def get_offset_fine(self):
        with self.attr_lock:
            offset = self.offset_fine
        return offset

    def get_offset_fine_read(self):
        with self.attr_lock:
            value = self.status_dict["offset_fine"]
        return value

    def set_offset_coarse(self, offset_coarse):
        root.info("Setting coarse offset {0}".format(offset_coarse))
        with self.attr_lock:
            self.offset_coarse = offset_coarse
        self.set_bucket(self.target_bucket)

            # offset = offset_coarse + self.target_bucket * 4
            # if offset > 255:
            #     root.error("Coarse offset {0} out of range, resulting offset {1}".format(offset_coarse, offset))
            #     raise ValueError("Coarse offset {0} out of range, resulting offset {1}".format(offset_coarse, offset))
            #
            # self._write_byte(offset, self.mode_dict["bucket"])
            # self.offset_coarse = offset_coarse

    def get_offset_coarse(self):
        with self.attr_lock:
            offset = self.offset_coarse
        return offset

    def get_offset_coarse_read(self):
        with self.attr_lock:
            value = self.status_dict["offset_coarse"]
        return value

    def set_avg_phase_advance(self, phase_adv):
        with self.attr_lock:
            self.phase_adv = phase_adv

    def set_outdelay_linac(self, delay_count):
        self._write_32bit_delay(delay_count, self.mode_dict["outdelay_2hz"])
        with self.attr_lock:
            self.outdelay_2hz = delay_count

    def get_outdelay_linac(self):
        with self.attr_lock:
            outdelay = self.outdelay_2hz
        return outdelay

    def get_outdelay_linac_read(self):
        with self.attr_lock:
            outdelay = self.status_dict["outdelay_linac"]
        return outdelay

    def set_outdelay_diag(self, delay_count: np.uint32):
        self._write_32bit_delay(delay_count, self.mode_dict["outdelay_diag"])
        with self.attr_lock:
            self.outdelay_diag = delay_count

    def get_outdelay_diag(self):
        with self.attr_lock:
            outdelay = self.outdelay_diag
        return outdelay

    def get_outdelay_diag_read(self):
        with self.attr_lock:
            outdelay = self.status_dict["outdelay_diag"]
        return outdelay

    def set_outdelay_laser(self, delay_count):
        self._write_32bit_delay(delay_count, self.mode_dict["outdelay_20hz"])
        with self.attr_lock:
            self.outdelay_20hz = delay_count
        # with self.attr_lock:
        #     low = np.uint8(delay_count % 256)
        #     high = np.uint8(delay_count / 256)
        #     addr = self.mode_dict["outdelay_20hz"]
        #     root.info("Setting laser outdelay to low {1}, high {2}".format(addr, low, high))
        #     self._write_byte(np.uint8(1), self.mode_dict["pause_trig"])
        #     self._write_byte(low, addr)
        #     time.sleep(0.001)
        #     self._write_byte(high, addr)
        #     self._write_byte(np.uint8(0), self.mode_dict["pause_trig"])
        #     self.outdelay_20hz = delay_count

    def get_outdelay_laser(self):
        with self.attr_lock:
            outdelay = self.outdelay_20hz
        return outdelay

    def get_outdelay_laser_read(self):
        with self.attr_lock:
            outdelay = self.status_dict["outdelay_20hz"]
        return outdelay

    def set_outdelay_100hz(self, delay_count):
        self._write_32bit_delay(delay_count, self.mode_dict["outdelay_100hz"])
        with self.attr_lock:
            self.outdelay_100hz = delay_count

    def get_outdelay_100hz(self):
        with self.attr_lock:
            outdelay = self.outdelay_100hz
        return outdelay

    def get_outdelay_100hz_read(self):
        with self.attr_lock:
            outdelay = self.status_dict["outdelay_100hz"]
        return outdelay

    def set_outdelay_500hz(self, delay_count):
        self._write_32bit_delay(delay_count, self.mode_dict["outdelay_500hz"])
        with self.attr_lock:
            self.outdelay_500hz = delay_count

    def get_outdelay_500hz(self):
        with self.attr_lock:
            outdelay = self.outdelay_500hz
        return outdelay

    def get_outdelay_500hz_read(self):
        with self.attr_lock:
            outdelay = self.status_dict["outdelay_500hz"]
        return outdelay

    def set_backevent_enable(self, enable: bool):
        """

        :param enable: Set to True if back events should be transmitted to the EVR
        :return:
        """
        data = np.uint8(enable)
        self._write_byte(data, self.mode_dict["backevent_enable"])
        with self.attr_lock:
            self.backevent_enable_flag = enable

    def get_backevent_enable(self):
        return self.backevent_enable_flag

    def set_fillpattern(self, fillpattern_list: list):
        with self.attr_lock:
            self.fillpattern_list = fillpattern_list
            data = [np.uint8(a) for a in fillpattern_list]
            root.info(f"Setting fillpattern {len(fillpattern_list)} positions")
            self._write_byte(np.uint8(1), self.mode_dict["pause_trig"])
            time.sleep(0.001)

            for b in data:
                self._write_byte(b, self.mode_dict["fillpattern"])
                time.sleep(0.001)

            # Strobe done pin after data list is written
            time.sleep(self.strobe_time)
            gpio.output(self.pin_dict["done"], 1)
            time.sleep(self.strobe_time)
            gpio.output(self.pin_dict["done"], 0)
            time.sleep(self.strobe_time)
            self._write_byte(np.uint8(0), self.mode_dict["pause_trig"])

    def get_fillpattern(self):
        with self.attr_lock:
            fillpattern = copy.copy(self.fillpattern_list)
        return fillpattern

    def write_bitfile(self, filename):
        root.info(f"Writing bit file {filename} to FPGA")
        with self.attr_lock:
            self.writing_bitfile_flag = True
        cmd = f"djtgcfg prog -d CmodS6 -i 0 -f {filename}"
        exitcode = os.system(cmd)
        root.info(f"Command '{cmd}' returned {exitcode}")
        time.sleep(2)
        with self.attr_lock:
            self.writing_bitfile_flag = False
        return exitcode

    def reset_statemachines(self):
        root.info("Resetting state machines")
        time.sleep(self.strobe_time)
        gpio.output(self.pin_dict["reset"], 1)
        time.sleep(self.strobe_time)
        gpio.output(self.pin_dict["reset"], 0)
        time.sleep(self.strobe_time)


if __name__ == "__main__":
    rpc = RPiCoincidenceController(strobe_time=0.001)
