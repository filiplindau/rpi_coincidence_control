"""
Created: 2018-10-15

Device server for control of the photocathode gun coincidence trigger generator FPGA
using a raspberry pi.

@author Filip Lindau
"""

import time
import PyTango as pt
from PyTango.server import Device, DeviceMeta, command
from PyTango.server import attribute
from PyTango.server import device_property

from rpi_coincidence_control import RPiCoincidenceController
import threading
import numpy as np


class CoincidenceDS(Device):
    __metaclass__ = DeviceMeta

    bucket = attribute(label="Inject bucket",
                       dtype=int,
                       access=pt.AttrWriteType.READ_WRITE,
                       display_level=pt.DispLevel.OPERATOR,
                       unit="nbr",
                       format="%3d",
                       min_value=0,
                       max_value=704,
                       fget="get_bucket",
                       fset="set_bucket",
                       doc="Target bucket to inject into",
                       memorized=True,
                       hw_memorized=False)

    # time_window = attribute(label="Time window",
    #                         dtype=float,
    #                         access=pt.AttrWriteType.READ_WRITE,
    #                         display_level=pt.DispLevel.EXPERT,
    #                         unit="ps",
    #                         format="%4.1f",
    #                         min_value=0.0,
    #                         max_value=2000.0,
    #                         fget="get_timewindow",
    #                         fset="set_timewindow",
    #                         doc="Time window for coincidence to trigger",
    #                         memorized=True,
    #                         hw_memorized=True)

    delay_fine_offset = attribute(label="Delay fine offset",
                                  dtype=int,
                                  access=pt.AttrWriteType.READ_WRITE,
                                  display_level=pt.DispLevel.EXPERT,
                                  unit="taps",
                                  format="%3d",
                                  min_value=0,
                                  max_value=255,
                                  fget="get_offset_fine",
                                  fset="set_offset_fine",
                                  doc="Delay time offset for coincidence generation, "
                                      "set for ring bucket fill rate optimization",
                                  memorized=True,
                                  hw_memorized=False)

    delay_coarse_offset = attribute(label="Delay 2.5 ns steps",
                                    dtype=int,
                                    access=pt.AttrWriteType.READ_WRITE,
                                    display_level=pt.DispLevel.EXPERT,
                                    unit="2.5 ns steps",
                                    format="%3d",
                                    min_value=0,
                                    max_value=255,
                                    fget="get_offset_coarse",
                                    fset="set_offset_coarse",
                                    doc="Delay time offset for coincidence generation, "
                                        "set for ring bucket fill rate optimization. Each step is 2.5 ns.",
                                    memorized=True,
                                    hw_memorized=False)

    laser_trig = attribute(label="Laser trigger source",
                           dtype=str,
                           access=pt.AttrWriteType.READ_WRITE,
                           display_level=pt.DispLevel.EXPERT,
                           unit="",
                           format="",
                           fget="get_laser_trig",
                           fset="set_laser_trig",
                           doc="Select laser trigger source MRF or COINCIDENCE",
                           memorized=True,
                           hw_memorized=False)

    ring_rf = attribute(label="Ring RF source",
                        dtype=str,
                        access=pt.AttrWriteType.READ_WRITE,
                        display_level=pt.DispLevel.EXPERT,
                        unit="",
                        format="",
                        fget="get_ring_rf",
                        fset="set_ring_rf",
                        doc="Select ring RF source REV_CLOCK or 100MHZ",
                        memorized=True,
                        hw_memorized=False)

    outdelay_linac = attribute(label="Linac trig outdelay",
                               dtype=float,
                               access=pt.AttrWriteType.READ_WRITE,
                               display_level=pt.DispLevel.EXPERT,
                               unit="s",
                               format="%10.9f",
                               min_value=0,
                               max_value=65536,
                               fget="get_outdelay_linac",
                               fset="set_outdelay_linac",
                               doc="Linac trig output delay in seconds. Minimum step size is 13 ns / clock multiplier (=8 normally).",
                               memorized=True,
                               hw_memorized=False)

    outdelay_diag = attribute(label="Diagnostics trig outdelay",
                               dtype=float,
                               access=pt.AttrWriteType.READ_WRITE,
                               display_level=pt.DispLevel.EXPERT,
                               unit="s",
                               format="%10.9f",
                               min_value=0,
                               max_value=65536,
                               fget="get_outdelay_diag",
                               fset="set_outdelay_diag",
                               doc="Diagnostics trig output delay in seconds. Minimum step size is 13 ns / clock multiplier (=8 normally).",
                               memorized=True,
                               hw_memorized=False)

    outdelay_laser = attribute(label="Laser trig outdelay",
                               dtype=float,
                               access=pt.AttrWriteType.READ_WRITE,
                               display_level=pt.DispLevel.EXPERT,
                               unit="s",
                               format="%10.9f",
                               min_value=0,
                               max_value=65536,
                               fget="get_outdelay_laser",
                               fset="set_outdelay_laser",
                               doc="Laser trig output delay in seconds. Minimum step size is 13 ns / clock multiplier (=8 normally).",
                               memorized=True,
                               hw_memorized=False)

    outdelay_100hz = attribute(label="Laser 100 Hz trig outdelay",
                               dtype=float,
                               access=pt.AttrWriteType.READ_WRITE,
                               display_level=pt.DispLevel.EXPERT,
                               unit="s",
                               format="%10.9f",
                               min_value=0,
                               max_value=65536,
                               fget="get_outdelay_100hz",
                               fset="set_outdelay_100hz",
                               doc="Laser 100 Hz trig output delay in seconds. Minimum step size is 13 ns / clock multiplier (=8 normally).",
                               memorized=True,
                               hw_memorized=False)

    outdelay_500hz = attribute(label="Laser 500 Hz trig outdelay",
                               dtype=float,
                               access=pt.AttrWriteType.READ_WRITE,
                               display_level=pt.DispLevel.EXPERT,
                               unit="s",
                               format="%10.9f",
                               min_value=0,
                               max_value=65536,
                               fget="get_outdelay_500hz",
                               fset="set_outdelay_500hz",
                               doc="Laser 500 Hz trig output delay in seconds. Minimum step size is 13 ns / clock multiplier (=8 normally).",
                               memorized=True,
                               hw_memorized=False)

    outdelay_linac_counter = attribute(label="Linac trig outdelay FPGA counter",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_linac_count",
                               doc="Linac trig output delay in FPGA clock counts.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_linac_counter_read = attribute(label="Linac trig outdelay FPGA counter readback",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_linac_count_read",
                               doc="Linac trig output delay in FPGA clock counts read from device.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_laser_counter = attribute(label="Laser outdelay FPGA counter",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_laser_count",
                               doc="Laser chopper wheel output delay in FPGA clock counts.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_laser_counter_read = attribute(label="Laser 20Hz trig outdelay FPGA counter readback",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_laser_count_read",
                               doc="Laser 20Hz trig output delay in FPGA clock counts read from device.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_100hz_counter = attribute(label="Laser 100Hz trig outdelay FPGA counter",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_100hz_count",
                               doc="Laser 100Hz trig output delay in FPGA clock counts.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_100hz_counter_read = attribute(label="Laser 100Hz trig outdelay FPGA counter readback",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_100hz_count_read",
                               doc="Laser 100Hz trig output delay in FPGA clock counts read from device.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_500hz_counter = attribute(label="Laser 500Hz trig outdelay FPGA counter",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_500hz_count",
                               doc="Laser 500Hz trig output delay in FPGA clock counts as written.",
                               memorized=False,
                               hw_memorized=False)

    outdelay_500hz_counter_read = attribute(label="Laser 500Hz trig outdelay FPGA counter readback",
                               dtype=int,
                               access=pt.AttrWriteType.READ,
                               display_level=pt.DispLevel.EXPERT,
                               unit="counts",
                               format="%9d",
                               min_value=0,
                               fget="get_outdelay_500hz_count_read",
                               doc="Laser 500Hz trig output delay in FPGA clock counts read from device.",
                               memorized=False,
                               hw_memorized=False)

    backevent_enable_state = attribute(label="Back event enable state",
                                       dtype=bool,
                                       access=pt.AttrWriteType.READ,
                                       display_level=pt.DispLevel.OPERATOR,
                                       fget="get_backevent_enable",
                                       doc="Return state of back event enable")

    n_buckets = device_property(dtype=int,
                                doc="Number of buckets in ring",
                                default_value=176)

    time_window = device_property(dtype=float,
                                doc="Coincidence time window in ps",
                                default_value=300)

    clock_multiplier = device_property(dtype=int,
                                       doc="Internal clock is base clock (77/2 MHz) multiplied by this number",
                                       default_value=1)

    data_pins = device_property(dtype=pt.DevVarShortArray,
                                doc="RPi pin numbers of the 8 data bits for FPGA transfer",
                                default_value=[29, 31, 33, 35, 37, 40, 38, 36])

    mode_pins = device_property(dtype=pt.DevVarShortArray,
                                doc="RPi pin numbers of the mode bits for FPGA transfer",
                                default_value=[32, 22, 18, 16])

    strobe_pin = device_property(dtype=int,
                                 doc="RPi pin number of the strobe for FPGA transfer",
                                 default_value=12)

    reset_pin = device_property(dtype=int,
                                doc="RPi pin number of the reset for FPGA state machines",
                                default_value=13)

    done_pin = device_property(dtype=int,
                               doc="RPi pin number of the done signal after 4 byte transfer",
                               default_value=8)

    strobe_time = device_property(dtype=float,
                                  doc="Time to assert new data with strobe signal (s)",
                                  default_value=0.005)

    delay_step = device_property(dtype=float,
                                 doc="Delay offset time step size (ps)",
                                 default_value=23.0)

    fpga_bit_file = device_property(dtype=str,
                                    doc="Bit file name (including path) written to the FPGA at init",
                                    default_value="./main.bit")

    def init_device(self):
        self.debug_stream("In init_device:")
        Device.init_device(self)
        self.set_state(pt.DevState.INIT)
        self._backevent_enable_data = False
        self.debug_stream("data_pins: {0}".format(self.data_pins))
        self.set_status("INIT\nCreating FPGA controller")
        try:
            if len(self.data_pins) != 8:
                self.set_status(f"Device property 'data_pins' must have 8 values. Got {self.data_pins}.")
                self.set_state(pt.DevState.FAULT)
                return
        except TypeError:
            self.set_status(f"Device property 'data_pins' must have 8 values. Got {self.data_pins}.")
            self.set_state(pt.DevState.FAULT)
            return
        try:
            if len(self.mode_pins) != 4:
                self.set_status(f"Device property 'mode_pins' must have 4 values. Got {self.mode_pins}.")
                self.set_state(pt.DevState.FAULT)
                return
        except TypeError:
            self.set_status(f"Device property 'mode_pins' must have 4 values. Got {self.mode_pins}.")
            self.set_state(pt.DevState.FAULT)
            return

        try:
            self.controller = RPiCoincidenceController(data_pins=self.data_pins,
                                                       mode_pins=self.mode_pins,
                                                       strobe_pin=self.strobe_pin,
                                                       strobe_time=self.strobe_time,
                                                       reset_pin=self.reset_pin,
                                                       done_pin=self.done_pin,
                                                       n_buckets=self.n_buckets,
                                                       ignore_gpio_errors=True)
        except SystemError as e:
            self.error_stream(f"Error creating controller object: {e}")
            self.set_state(pt.DevState.FAULT)
            self.set_status(f"Error creating controller object: {e}")
        self.controller.set_avg_phase_advance(self.delay_step * 1e-12)
        self.controller.set_window(self.time_window)
        self._dt = 1 / (self.clock_multiplier * 2998.5e6 / 39 / 2)
        self.info_stream(f"Clock multiplier {self.clock_multiplier} => {self._dt * 1e9:.3f} ns step")
        self.thread = threading.Thread(target=self._write_bit_file)
        self.thread.start()

    def get_bucket(self):
        self.debug_stream("In get_bucket:")
        return self.controller.get_bucket(), time.time(), pt.AttrQuality.ATTR_VALID

    def set_bucket(self, new_bucket):
        self.debug_stream("In set_bucket: New bucket " + str(new_bucket))
        if self.get_state() == pt.DevState.ON:
            try:
                self.info_stream(f"Sending bucket {new_bucket}")
                self.controller.set_bucket(new_bucket)
            except ValueError:
                raise

    def get_timewindow(self):
        self.debug_stream("In get_time_window:")
        return self.controller.get_window(), time.time(), pt.AttrQuality.ATTR_VALID

    def set_timewindow(self, new_window):
        self.debug_stream("In set_time_window: New time window {0} ps".format(new_window))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_window(new_window)

    def get_laser_trig(self):
        self.debug_stream("In get_laser_trig:")
        return self.controller.get_laser_trig(), time.time(), pt.AttrQuality.ATTR_VALID

    def set_laser_trig(self, trig_source):
        self.debug_stream("In set_laser_trig: New trig source {0}".format(trig_source.upper()))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_laser_trig(trig_source)

    def get_ring_rf(self):
        self.debug_stream("In get_ring_rf:")
        return self.controller.get_ring_rf_source(), time.time(), pt.AttrQuality.ATTR_VALID

    def set_ring_rf(self, new_ring_rf):
        self.debug_stream("In set_ring_rf: New RF {0}".format(new_ring_rf.upper()))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_ring_rf_source(new_ring_rf)

    def get_offset_fine(self):
        self.debug_stream("In get_offset_fine:")
        return self.controller.get_offset_fine(), time.time(), pt.AttrQuality.ATTR_VALID

    def set_offset_fine(self, new_offset):
        self.debug_stream("In set_offset_fine: New offset {0} taps".format(new_offset))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_offset_fine(new_offset)

    def get_offset_coarse(self):
        self.debug_stream("In get_offset_coarse:")
        return self.controller.get_offset_coarse(), time.time(), pt.AttrQuality.ATTR_VALID

    def set_offset_coarse(self, new_offset):
        self.debug_stream("In set_offset_coarse: New offset {0} x 2.5 ns".format(new_offset))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_offset_coarse(new_offset)

    def get_outdelay_linac(self):
        self.debug_stream("In get_outdelay_linac:")
        outdelay = self._dt * self.controller.get_outdelay_linac()
        return outdelay, time.time(), pt.AttrQuality.ATTR_VALID

    def set_outdelay_linac(self, new_delay):
        outdelay_count = int(new_delay / self._dt)
        self.debug_stream("In set_outdelay_linac: New delay {0} s, {1} counts".format(outdelay_count*self._dt,
                                                                                      outdelay_count))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_outdelay_linac(outdelay_count)

    def get_outdelay_diag(self):
        self.debug_stream("In get_outdelay_diag:")
        outdelay = self._dt * self.controller.get_outdelay_diag()
        return outdelay, time.time(), pt.AttrQuality.ATTR_VALID

    def set_outdelay_diag(self, new_delay):
        outdelay_count = int(new_delay / self._dt)
        self.debug_stream("In set_outdelay_diag: New delay {0} s, {1} counts".format(outdelay_count*self._dt,
                                                                                      outdelay_count))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_outdelay_diag(outdelay_count)

    def get_outdelay_laser(self):
        self.debug_stream("In get_outdelay_laser:")
        outdelay = self._dt * self.controller.get_outdelay_laser()
        return outdelay, time.time(), pt.AttrQuality.ATTR_VALID

    def set_outdelay_laser(self, new_delay):
        outdelay_count = int(new_delay / self._dt)
        self.debug_stream("In set_outdelay_laser: New delay {0} s, {1} counts".format(outdelay_count*self._dt,
                                                                                      outdelay_count))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_outdelay_laser(outdelay_count)

    def get_outdelay_100hz(self):
        self.debug_stream("In get_outdelay_100hz:")
        outdelay = self._dt * self.controller.get_outdelay_100hz()
        return outdelay, time.time(), pt.AttrQuality.ATTR_VALID

    def set_outdelay_100hz(self, new_delay):
        outdelay_count = int(new_delay / self._dt)
        self.debug_stream("In set_outdelay_100hz: New delay {0} s, {1} counts".format(outdelay_count*self._dt,
                                                                                      outdelay_count))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_outdelay_100hz(outdelay_count)

    def get_outdelay_500hz(self):
        self.debug_stream("In get_outdelay_500hz:")
        outdelay = self._dt * self.controller.get_outdelay_500hz()
        return outdelay, time.time(), pt.AttrQuality.ATTR_VALID

    def set_outdelay_500hz(self, new_delay):
        outdelay_count = int(new_delay / self._dt)
        self.debug_stream("In set_outdelay_500hz: New delay {0} s, {1} counts".format(outdelay_count*self._dt,
                                                                                      outdelay_count))
        if self.get_state() == pt.DevState.ON:
            self.controller.set_outdelay_500hz(outdelay_count)

    def get_outdelay_diag_count(self):
        self.debug_stream("In get_outdelay_diag_count_read:")
        count = self.controller.get_outdelay_diag_read()
        return count

    def get_outdelay_linac_count(self):
        self.debug_stream("In get_outdelay_linac_count:")
        count = self.controller.get_outdelay_linac()
        return count

    def get_outdelay_linac_count_read(self):
        self.debug_stream("In get_outdelay_linac_count_read:")
        count = self.controller.get_outdelay_linac_read()
        return count

    def get_outdelay_laser_count(self):
        self.debug_stream("In get_outdelay_laser_count:")
        count = self.controller.get_outdelay_laser()
        return count

    def get_outdelay_laser_count_read(self):
        self.debug_stream("In get_outdelay_laser_count_read:")
        count = self.controller.get_outdelay_laser_read()
        return count

    def get_outdelay_100hz_count(self):
        self.debug_stream("In get_outdelay_100hz_count:")
        count = self.controller.get_outdelay_100hz()
        return count

    def get_outdelay_100hz_count_read(self):
        self.debug_stream("In get_outdelay_100hz_count_read:")
        count = self.controller.get_outdelay_100hz_read()
        return count

    def get_outdelay_500hz_count(self):
        self.debug_stream("In get_outdelay_500hz_count:")
        count = self.controller.get_outdelay_500hz()
        return count

    def get_outdelay_500hz_count_read(self):
        self.debug_stream("In get_outdelay_500hz_count_read:")
        count = self.controller.get_outdelay_500hz_read()
        return count

    def set_fillpattern(self, fillpattern):
        self.controller.set_fillpattern(fillpattern)

    def get_fillpattern(self):
        fillpattern = self.controller.get_fillpattern()
        return fillpattern

    def get_backevent_enable(self):
        be = self.controller.get_backevent_enable()
        return be

    def _write_bit_file(self):
        self.set_status(f"INIT\nWriting FPGA bit file {self.fpga_bit_file}")
        exitcode = self.controller.write_bitfile(self.fpga_bit_file)
        time.sleep(4)
        if exitcode == 0:
            self.update_status("Getting memorized values")
            db = pt.Util.instance().get_database()
            dev_name = self.get_name()

            def get_attr_value_from_db(db, dev_name, attr_name, default_value):
                prop_query = {attr_name: ["__value"]}
                try:
                    res = db.get_device_attribute_property(dev_name, prop_query)
                except Exception as e:
                    self.error_stream(f"DB query failed: {e}")
                    return default_value

                if attr_name in res and '__value' in res[attr_name]:
                    val_list = res[attr_name]['__value']  # sequence of strings
                    if val_list:
                        # Convert the stored string value to the correct type (float here)
                        last_value_str = val_list[0]
                        self.debug_stream(f"Memorized value of {attr_name}: {last_value_str}")
                        # Now you can use last_value as needed
                        # e.g. set an internal variable or call the write callback manually
                        return last_value_str
                    else:
                        self.warning_stream(f"No stored value for attribute {attr_name}")
                        return default_value
                else:
                    self.warning_stream(f"Attribute {attr_name} not found in DB or has no __value")
                    return default_value

            value = int(get_attr_value_from_db(db, dev_name, "bucket", 0))
            self.controller.set_bucket(value)
            value = int(get_attr_value_from_db(db, dev_name, "delay_fine_offset", 0))
            self.controller.set_offset_fine(value)
            value = int(get_attr_value_from_db(db, dev_name, "delay_coarse_offset", 0))
            self.controller.set_offset_coarse(value)
            dt = 1 / (self.clock_multiplier * 2998.5e6 / 39 / 2)
            self.controller.reset_statemachines()
            value = int(np.round(float(get_attr_value_from_db(db, dev_name, "outdelay_linac", 0.008)) / dt))
            self.controller.set_outdelay_linac(value)
            value = np.uint32(np.round(float(get_attr_value_from_db(db, dev_name, "outdelay_diag", 0.008)) / dt))
            self.controller.set_outdelay_diag(value)
            value = np.uint32(np.round(float(get_attr_value_from_db(db, dev_name, "outdelay_laser", 0.008)) / dt))
            self.controller.set_outdelay_laser(value)
            value = np.uint32(np.round(float(get_attr_value_from_db(db, dev_name, "outdelay_100hz", 0.008)) / dt))
            self.controller.set_outdelay_100hz(value)
            value = np.uint32(np.round(float(get_attr_value_from_db(db, dev_name, "outdelay_500hz", 0)) / dt))
            self.controller.set_outdelay_500hz(value)
            self.controller.set_backevent_enable(False)
            self._backevent_enable_data = False

            self.set_state(pt.DevState.ON)
            self.update_status("Ready")
        else:
            self.set_state(pt.DevState.ALARM)
            self.update_status(f"Error writing FPGA bitfile: {exitcode}")

    def update_status(self, msg=None):
        if msg is None:
            s = self.get_status().split("\n")[0]
        else:
            s = msg
        if self.get_state() in [pt.DevState.ON, pt.DevState.FAULT, pt.DevState.ALARM]:
            if self._backevent_enable_data:
                s += "\n\nBack events ENABLED"
            else:
                s += "\n\nBack events DISABLED"
        self.set_status(s)

    @command(dtype_in=None)
    def reset_statemachines(self):
        self.info_stream("Resetting state machines")
        self.controller.reset_statemachines()

    @command(dtype_in=None)
    def enable_backevent(self):
        self.info_stream("Enabling back event output")
        self.controller.set_backevent_enable(True)
        self._backevent_enable_data = True
        self.update_status(None)

    @command(dtype_in=None)
    def disable_backevent(self):
        self.info_stream("Disabling back event output")
        self.controller.set_backevent_enable(False)
        self._backevent_enable_data = False
        self.update_status(None)


if __name__ == "__main__":
    pt.server.server_run((CoincidenceDS,))
