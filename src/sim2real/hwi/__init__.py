"""hwi: a hardware folder (robot_msgs hwc/1, PEP 0003) on any backend, from one command.

- `cli`: the ``hwi`` command (launch / check / verb / lock / show); ``python -m sim2real.hwi`` is the same.
- `backends`: a folder's ``HARDWARE.backends`` key -> a sim2real BackendConfig, and `connect`, which always builds through
  `HardwareInterface.from_hardware_folder`.
- `datasheet`: each component's ranges from robotparts by its `PartUse` ids (never a retyped number).
- `table`: the live terminal table (angles shown in degrees, SI underneath).
- `checkouts`: sibling repos put on sys.path on demand (sim2real.paths), never added to the lock.

The conformance gates live beside the backends, in sim2real.hardware.conformance.
"""
