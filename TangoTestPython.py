"""
Created: 2025-05-13

Device server for testing setting memorized attributes in a thread in init_device.

@author Filip Lindau
"""

import time
import PyTango as pt
from PyTango.server import Device, DeviceMeta, command
from PyTango.server import attribute
from PyTango.server import device_property

import threading


class TangoTestPython(Device):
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

    clock_multiplier = device_property(dtype=int,
                                       doc="Internal clock is base clock (77/2 MHz) multiplied by this number",
                                       default_value=1)

    def init_device(self):
        self.debug_stream("In init_device:")
        Device.init_device(self)
        self.set_state(pt.DevState.INIT)
        self._backevent_enable_data = False
        self._bucket_data = 0

        self.set_status("INIT\nCreating FPGA controller")

        self._dt = 1 / (self.clock_multiplier * 2998.5e6 / 39 / 2)
        self.info_stream(f"Clock multiplier {self.clock_multiplier} => {self._dt * 1e9:.3f} ns step")
        self.thread = threading.Thread(target=self._write_bit_file)
        self.thread.start()

    def get_bucket(self):
        self.debug_stream("In get_bucket:")
        return self._bucket_data, time.time(), pt.AttrQuality.ATTR_VALID

    def set_bucket(self, new_bucket):
        self.info_stream("In set_bucket: New bucket " + str(new_bucket))
        if self.get_state() == pt.DevState.ON:
            try:
                self.info_stream(f"Sending bucket {new_bucket}")
                self._bucket_data = new_bucket
            except ValueError:
                raise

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

    def _write_bit_file(self):
        self.set_status(f"INIT\nWriting FPGA bit file")
        exitcode = 0
        db = pt.Util.instance().get_database()
        dev_name = self.get_name()

        attr_name = "bucket"
        prop_query = {attr_name: ["__value"]}
        try:
            res = db.get_device_attribute_property(dev_name, prop_query)
        except Exception as e:
            self.error_stream(f"DB query failed: {e}")
            return
        self.info_stream(f"res {res}")
        # The result is a dict: { attr_name: { '__value': DbDatum([...]) } }
        if attr_name in res and '__value' in res[attr_name]:
            val_list = res[attr_name]['__value']  # sequence of strings
            if val_list:
                # Convert the stored string value to the correct type (float here)
                last_value = int(val_list[0])
                self.info_stream(f"Memorized value of {attr_name}: {last_value}")
                # Now you can use last_value as needed
                # e.g. set an internal variable or call the write callback manually
                self._bucket_data = last_value
            else:
                self.warning_stream(f"No stored value for attribute {attr_name}")
        else:
            self.warning_stream(f"Attribute {attr_name} not found in DB or has no __value")
        time.sleep(5)
        if exitcode == 0:
            self.set_state(pt.DevState.ON)
            self.update_status("Ready")

            self._backevent_enable_data = False
        #            self.disable_backevent()
        else:
            self.set_state(pt.DevState.ALARM)
            self.update_status(f"Error writing FPGA bitfile: {exitcode}")

    @command(dtype_in=None)
    def disable_backevent(self):
        self.info_stream("Disabling back event output")
        self._backevent_enable_data = False
        self.update_status(None)


if __name__ == "__main__":
    pt.server.server_run((TangoTestPython,))