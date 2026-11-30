"""
cell_logic.py -- the OpenPLC cell program (openplc_ros2_pick_place) as plain Python.

[experiment kit] Used by ros_sequencer.py for the no-PLC baseline; kept free of ROS
imports so it can be tested on its own (tests/test_cell_logic.py).
"""

INPUTS = ["start_pb", "stop_pb", "reset_pb", "auto_mode", "safety_ok", "part_at_pick",
          "place_area_clear", "robot_home", "robot_busy", "robot_done", "robot_fault"]
INPUT_DEFAULTS = {"auto_mode": True, "safety_ok": True, "place_area_clear": True, "robot_home": True}


class TON:
    """IEC 61131-3 on-delay timer."""

    def __init__(self):
        self.t0 = None

    def __call__(self, inp, pt, now):
        if not inp:
            self.t0 = None
            return False
        if self.t0 is None:
            self.t0 = now
        return now - self.t0 >= pt


class CellLogic:
    """One PLC scan per call to scan(); mirrors openplc_ros2_pick_place line by line."""

    def __init__(self, robot_timeout=60.0, part_timeout=30.0):
        self.robot_timeout_pt, self.part_timeout_pt = robot_timeout, part_timeout
        self.state, self.run_latch, self.fault_code, self.cycle_count = 0, False, 0, 0
        self.robot_timeout, self.part_timeout = TON(), TON()
        self.out = {"conveyor_run": False, "robot_start": False, "robot_reset": False, "move_home": False}

    def scan(self, x, now, communication_ok=True):
        # timers see the state and outputs of the previous scan, as in the PLC program
        rt_q = self.robot_timeout(self.state in (20, 30, 40), self.robot_timeout_pt, now)
        pt_q = self.part_timeout(self.state == 10 and self.run_latch and self.out["conveyor_run"],
                                 self.part_timeout_pt, now)
        conv = start = reset = home = False
        s = self.state
        if not x["safety_ok"]:
            self.run_latch, s, self.fault_code = False, 900, 100
        elif not communication_ok:
            self.run_latch, s, self.fault_code = False, 900, 101
        elif x["robot_fault"]:
            self.run_latch, s, self.fault_code = False, 900, 102
            reset = x["reset_pb"] and x["safety_ok"] and communication_ok
        elif x["stop_pb"] or not x["auto_mode"]:
            self.run_latch = False
            if s != 900:
                s = 0
        elif s == 0:
            self.run_latch = False
            if x["safety_ok"] and communication_ok and not x["robot_home"] and not x["robot_busy"] \
                    and not x["robot_fault"]:
                home = True
            if x["start_pb"] and x["auto_mode"] and x["safety_ok"] and communication_ok and not x["robot_fault"]:
                self.run_latch, self.fault_code, s = True, 0, 10
        elif s == 10:
            self.run_latch, conv = True, True
            if x["part_at_pick"]:
                conv, s = False, 20
            elif pt_q:
                self.run_latch, self.fault_code, s = False, 203, 900
        elif s == 20:
            self.run_latch = True
            if x["robot_home"] and x["place_area_clear"] and not x["robot_busy"] and not x["robot_fault"]:
                s = 30
            elif rt_q:
                self.run_latch, self.fault_code, s = False, 204, 900
        elif s == 30:
            self.run_latch, start = True, True
            if x["robot_busy"]:
                start, s = False, 40
            elif rt_q:
                self.run_latch, start, self.fault_code, s = False, False, 201, 900
        elif s == 40:
            self.run_latch = True
            if x["robot_done"] and not x["robot_busy"]:
                self.cycle_count += 1
                s = 50
            elif rt_q:
                self.run_latch, self.fault_code, s = False, 202, 900
        elif s == 50:
            self.run_latch = True
            if not x["robot_done"] and not x["part_at_pick"]:
                s = 10
        elif s == 900:
            self.run_latch = False
            reset = x["reset_pb"] and x["safety_ok"] and communication_ok
            if x["reset_pb"] and x["safety_ok"] and communication_ok and not x["robot_fault"]:
                self.fault_code, s = 0, 0
        else:
            self.run_latch, self.fault_code, s = False, 999, 900
        self.state = s
        self.out = {"conveyor_run": conv, "robot_start": start, "robot_reset": reset, "move_home": home}
        return self.out
