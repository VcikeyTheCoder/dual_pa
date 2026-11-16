# Dual pressure advance for Kalico bleeding-edge-v2
#
# Copyright (C) 2026  VcikeyTheCoder
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# bleeding-edge-v2 can change the pressure advance at a given print time
# and blends every change over the smoothing window. This version uses
# that: the extruder kinematics stay as they are (input shaping, smoothers,
# time offset) and the PA is scheduled per move:
#   speeding up      push
#   steady speed     from push to pull over settle_time, in small steps
#   slowing down     pull (anything not settled is let go here)
# The advance is PA * velocity, so it is 0 again whenever the extruder
# stops: no filament is gained or lost.
import logging

from klippy import chelper

SETTLE_STEP = 0.010     # s between the PA steps of a settle


class DualPressureAdvance:
    def __init__(self, config):
        self.printer = config.get_printer()
        parts = config.get_name().split()
        self.name = config.get_name()
        self.extruder_name = parts[1] if len(parts) > 1 else 'extruder'
        self.push = config.getfloat('push_pressure_advance', None, minval=0.)
        self.pull = config.getfloat('pull_pressure_advance', None, minval=0.)
        self.settle_time = config.getfloat('settle_time', 0.2,
                                           minval=0., maxval=2.)
        self.smooth_time = config.getfloat('smooth_time', None, above=0.,
                                           maxval=0.2)
        self.extruder = None
        self.ready = False
        self.k = None                   # last scheduled PA
        self.settle = None              # (start time, PA at start)
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)
        self.printer.register_event_handler('klippy:ready',
                                            self._handle_ready)
        gcode = self.printer.lookup_object('gcode')
        if self.extruder_name == 'extruder':
            gcode.register_mux_command('SET_DUAL_PA', 'EXTRUDER', None,
                                       self.cmd_SET_DUAL_PA,
                                       desc=self.cmd_SET_DUAL_PA_help)
        gcode.register_mux_command('SET_DUAL_PA', 'EXTRUDER',
                                   self.extruder_name, self.cmd_SET_DUAL_PA,
                                   desc=self.cmd_SET_DUAL_PA_help)

    def _handle_connect(self):
        extruder = self.printer.lookup_object(self.extruder_name, None)
        es = getattr(extruder, 'extruder_stepper', None)
        if es is None or not hasattr(es, 'pa_model'):
            raise self.printer.config_error(
                "[%s]: this is the Kalico bleeding-edge-v2 version. Use "
                "install.sh for Klipper and Kalico main" % (self.name,))
        if es.pa_model.name != 'linear':
            raise self.printer.config_error(
                "[%s] needs pressure_advance_model: linear in [%s]"
                % (self.name, self.extruder_name))
        self.extruder = extruder
        if self.push is None:
            self.push = es.pa_model.pressure_advance
        if self.pull is None:
            self.pull = es.pa_model.pressure_advance
        if self.smooth_time is None:
            self.smooth_time = es.smoother.smooth_time
        self.orig_process_move = extruder.process_move
        extruder.process_move = self._process_move
        for obj in self._all_extruder_steppers():
            self._hook(obj)
        self._apply_models()

    def _handle_ready(self):
        self.ready = True

    def _all_extruder_steppers(self):
        out = list(self.extruder.get_extruder_steppers())
        for name, obj in self.printer.lookup_objects('extruder_stepper'):
            es = getattr(obj, 'extruder_stepper', None)
            if es is not None and es not in out:
                out.append(es)
        return out

    def _synced(self):
        return [es for es in self.extruder.get_extruder_steppers()
                if es.pa_model.name == 'linear']

    def _hook(self, es):
        orig_update = es._update_pressure_advance
        orig_sync = es.sync_to_extruder

        def update_pressure_advance(pa_model, time_offset):
            orig_update(pa_model, time_offset)
            # SET_PRESSURE_ADVANCE: push = pull = ADVANCE
            if (self.ready and pa_model.name == 'linear'
                    and es is self.extruder.extruder_stepper):
                self.push = self.pull = pa_model.pressure_advance
                self.smooth_time = es.smoother.smooth_time
                self.k = None

        def sync_to_extruder(extruder_name):
            orig_sync(extruder_name)
            if es in self.extruder.get_extruder_steppers():
                self._apply_models([es])

        es._update_pressure_advance = update_pressure_advance
        es.sync_to_extruder = sync_to_extruder

    def _apply_models(self, steppers=None):
        """Put the pull value (push when pull is 0) and the smoothing into
        the extruder's own PA model: it shows in the status and turns the
        PA smoothing on."""
        shown = self.pull or self.push
        steppers = steppers or self._synced()
        for es in steppers:
            es.pa_model.pressure_advance = shown
            es.smoother.smooth_time = self.smooth_time
            es.smoother.update_pa_model(es.pa_model)
            es.smoother.update_extruder_kinematics(es.sk_extruder)
            es.pa_enabled = es.pa_model.enabled()
        self.printer.lookup_object(
            'motion_queuing').check_step_generation_scan_windows()
        # the PA itself from the next move on, in order with the moves
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.register_lookahead_callback(
            lambda print_time: self._force(print_time, shown, steppers))

    def _force(self, print_time, k, steppers):
        ffi_main, ffi_lib = chelper.get_ffi()
        for es in steppers:
            ffi_lib.extruder_set_pressure_advance(
                es.sk_extruder, print_time, 1, [k], es.pa_model.get_func(),
                es.pressure_advance_time_offset)
        self.k = k

    def _schedule(self, print_time, k):
        if k == self.k:
            return
        ffi_main, ffi_lib = chelper.get_ffi()
        for es in self._synced():
            ffi_lib.extruder_set_pressure_advance(
                es.sk_extruder, print_time, 1, [k], es.pa_model.get_func(),
                es.pressure_advance_time_offset)
        self.k = k

    # Move queuing (wraps PrinterExtruder.process_move)
    def _process_move(self, print_time, move, ea_index):
        self.orig_process_move(print_time, move, ea_index)
        if not move.is_kinematic_move or move.axes_r[ea_index] <= 0.:
            return
        push, pull = self.push, self.pull
        if push == pull:
            self._schedule(print_time, pull)
            self.settle = None
            return
        t = print_time
        if move.accel_t:
            self._schedule(t, push)
            self.settle = None
            t += move.accel_t
        if move.cruise_t:
            end = t + move.cruise_t
            if self.settle is None and self.k is not None and self.k != pull:
                self.settle = (t, self.k)
            if self.settle is not None:
                self._settle(t, end)
            t = end
        if move.decel_t:
            self._schedule(t, pull)
            self.settle = None

    def _settle(self, start, end):
        t0, k0 = self.settle
        n = int(self.settle_time / SETTLE_STEP)
        if n < 1:
            return          # settle_time 0: let go at the slow-down
        dt = self.settle_time / n
        i = max(1, int((start - t0) / dt) + 1)
        while i <= n and t0 + i * dt < end:
            self._schedule(t0 + i * dt, k0 + (self.pull - k0) * i / n)
            i += 1
        if i > n:
            self.settle = None

    def get_status(self, eventtime):
        return {'push_pressure_advance': self.push,
                'pull_pressure_advance': self.pull,
                'settle_time': self.settle_time,
                'smooth_time': self.smooth_time,
                'steppers': len(self._synced()) if self.extruder else 0}

    cmd_SET_DUAL_PA_help = "Set push and pull pressure advance"

    def cmd_SET_DUAL_PA(self, gcmd):
        push = gcmd.get_float('PUSH', self.push, minval=0.)
        pull = gcmd.get_float('PULL', self.pull, minval=0.)
        settle = gcmd.get_float('SETTLE_TIME', self.settle_time,
                                minval=0., maxval=2.)
        smooth = gcmd.get_float('SMOOTH_TIME', self.smooth_time,
                                above=0., maxval=0.2)
        toolhead = self.printer.lookup_object('toolhead')
        was_on = bool(self.push or self.pull)
        if smooth != self.smooth_time or was_on != bool(push or pull):
            toolhead.flush_step_generation()
        self.push, self.pull = push, pull
        self.settle_time, self.smooth_time = settle, smooth
        self.settle = None
        self._apply_models()
        msg = ("push_pressure_advance: %.6f\n"
               "pull_pressure_advance: %.6f\n"
               "settle_time: %.6f\n"
               "smooth_time: %.6f" % (push, pull, settle, smooth))
        logging.info("%s: %s", self.name, msg.replace('\n', ' '))
        gcmd.respond_info(msg, log=False)


def load_config(config):
    return DualPressureAdvance(config)


def load_config_prefix(config):
    return DualPressureAdvance(config)
