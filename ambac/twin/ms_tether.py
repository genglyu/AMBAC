"""Coupled zero-g flight of the MSN-02, one or two forearms and powered reels.

The mother is braced at the measured joint angles. Its full inertia is the
Schur complement of the pre-existing free-base mass matrix after uncoupling.
Each module has a separate free joint. The extra one-coordinate inertances
represent balanced, counterrotating pairs of reel drums. They store energy,
not additional mass or linear/angular momentum of the spacecraft.

Positions are never prescribed between release and latch. MuJoCo integrates
the free bodies and drive speeds together, including all RK4 substages.
"""

from dataclasses import dataclass, replace
from time import perf_counter
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..simulate import _CALLBACK_LOCK
from .common import D2R, G0, ISP
from .condition import assemble
from .controller import Request, Snapshot
from .flight import PERIOD
from .ms_model import FOLDER
from .ms_reel import Experiment, Route, Vane, cross, guidance, line_force
from .ms_release import components, release
from .ms_vector import MainDrive

OUT = FOLDER / "tether"


def numbers(a):
    return " ".join(format(float(x), ".17g") for x in a)


def body(world, name, mass, inertia):
    w, V = np.linalg.eigh(inertia)
    if np.linalg.det(V) < 0:
        V[:, 0] *= -1
    q = Rotation.from_matrix(V).as_quat(scalar_first=True)
    b = ET.SubElement(world, "body", name=name)
    ET.SubElement(b, "freejoint")
    ET.SubElement(b, "inertial", mass=str(mass), pos="0 0 0", diaginertia=numbers(w), quat=numbers(q))
    return b


def make_model(mother, hands, dt):
    root = ET.Element("mujoco", model="wired_arm_lab")
    ET.SubElement(root, "compiler", inertiafromgeom="false", angle="radian")
    ET.SubElement(root, "option", gravity="0 0 0", integrator="RK4", timestep=str(dt))
    world = ET.SubElement(root, "worldbody")
    hull = body(world, "mother", mother.mass, mother.I)
    for p, loc, n in zip(mother.r.names, mother.sites, mother.nominal, strict=True):
        ET.SubElement(hull, "site", name=p, pos=numbers(loc), zaxis=numbers(n), size=".02")
    positions = [*mother.start.com, *mother.start.pos[3:7]]
    rates = [*mother.start.v, *mother.start.w]
    for h in hands:
        m = body(world, "hand_" + h.side, h.mass, h.I)
        positions.extend([*h.initial, *h.u["rotation_wxyz"]])
        rates.extend([*h.u["velocity_m_s"], *h.omega0])
        for k, point in zip(h.u["port_names"], h.jet.arms, strict=True):
            ET.SubElement(m, "site", name=k, pos=numbers(point), zaxis=numbers(h.axis), size=".02")
        ET.SubElement(m, "site", name="eye_" + h.side, pos=numbers(h.eye), size=".015")
        ET.SubElement(hull, "site", name="guide_" + h.side, pos=numbers(h.guide), size=".015")
    for h in hands:
        # A scalar inertance in a disconnected coordinate. One radian stands
        # for a metre of paid-out line. No world anchor acts on a free body.
        reel = ET.SubElement(world, "body", name="reel_" + h.side)
        ET.SubElement(reel, "joint", name="payout_" + h.side, type="hinge")
        ET.SubElement(reel, "inertial", mass="1", pos="0 0 0", diaginertia=numbers([h.cfg.drum_kg] * 3))
        # Pre-tension the drive by 2 mm at separation. The corresponding
        # elastic and drum kinetic energies are included in the initial ledger.
        positions.append(h.rest - 0.002 if h.cfg.reel == "controlled" else h.rest)
        velocity = np.array(h.u["velocity_m_s"]) + h.mount @ cross(h.omega0, h.eye)
        rates.append(h.direction @ (velocity - mother.start.v - cross(mother.start.w, h.guide)))
    ET.SubElement(
        ET.SubElement(root, "keyframe"),
        "key",
        name="released",
        qpos=numbers(positions),
        qvel=numbers(rates),
    )
    ET.indent(root)
    xml = ET.tostring(root, encoding="unicode")
    model = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, d, 0)
    return model, d, xml


@dataclass
class Reading:
    end: np.ndarray
    tip: np.ndarray
    direction: np.ndarray
    length: float
    rate: float
    T: float
    dissipated: float
    rope_energy: float
    seat: np.ndarray
    delta: np.ndarray
    velocity: np.ndarray
    rot: np.ndarray
    spin: np.ndarray
    axial: float
    advance: float
    radial: float
    tangent: float


class Mother:
    def __init__(self, change, cfg):
        self.cfg = cfg
        request = Request.parse(dict(state=change["state"]), online=True)
        self.craft = craft = request.craft
        self.r = r = craft.vehicle("native")
        self.start = Snapshot.start(request, r)
        self.mass = r.mass
        if r.m.nv != 6 or r.m.nu or r.m.opt.gravity.any():
            raise ValueError("Expected a braced body in free fall")
        x = r.at(r.rest)
        self.offset = x.c.copy()
        self.sites = x.r - self.offset
        self.nominal = x.n.copy()
        self.I = r.M[3:, 3:] - r.M[3:, :3] @ np.linalg.solve(r.M[:3, :3], r.M[:3, 3:])
        np.testing.assert_allclose(self.I @ self.start.w, self.start.H, atol=1e-6)
        self.home = self.start.com
        if set(cfg.disabled) - set(r.names):
            raise ValueError("Unknown failed mother valve")
        self.allowed = r.usable & ~np.isin(r.names, cfg.disabled)
        self.drive = (
            MainDrive(r, request.nozzle_axes, cfg.drive == "deploy") if cfg.drive != "fixed" else None
        )
        if self.drive is None:
            self.allowed &= ~np.isin(r.names, ["chest_l", "chest_r", "back_l", "back_r"])
        self.levels = np.zeros(r.ng)
        self.saturated = 0
        self.last_moment = np.zeros(3)

    def observe(self, d):
        self.pos = d.qpos[:3]
        self.vel = d.qvel[:3]
        self.R = d.xmat[1].reshape(3, 3)
        self.w = d.qvel[3:6]
        self.spin = self.R @ self.w

    def control(self, reaction, torque, reference=None):
        c = self.cfg
        r = self.r
        self.last_moment = torque
        self.levels.fill(0.0)
        if c.mother == "off":
            return
        # Rotation is body -> world. Measured translation and cable loads
        # are inertial. The torque demand is about the actual remaining COM.
        gain = 3.2
        if reference is None:
            error = -Rotation.from_matrix(self.R).as_rotvec()
            accel = gain * gain * (self.home - self.pos) - 2.0 * gain * self.vel
            alpha = gain * gain * error - 2.0 * gain * self.w
        else:
            accel, alpha = reference.command(self, gain)
        f = self.mass * (self.R.T @ accel)
        tau = self.I @ alpha + cross(self.w, self.I @ self.w)
        if c.mother == "feedforward":
            f -= self.R.T @ reaction
            tau -= self.R.T @ torque
        if c.mother == "attitude":
            f *= 0.0
        wrench = np.r_[f, tau]
        live = self.allowed.copy()
        if self.drive is not None:
            self.drive.aim(r.at(r.rest), wrench, live, PERIOD)
            live[self.drive.ids] &= self.drive.enabled()
        x = replace(r.at(r.rest), w=wrench)
        if np.max(abs(wrench)) < 1.0e-4:
            return
        try:
            self.levels = r.allocate(x, permitted=live)[0]
        except ValueError:
            self.levels, amount = r.capacity(x, permitted=live)
            if amount > 1.0:
                self.levels /= amount
            self.saturated += 1

    def thrust(self, phase):
        active = np.flatnonzero(self.levels)
        if self.drive is not None:
            n = self.drive.set_at(phase)
        if not len(active):
            return np.zeros(3), np.zeros(3)
        axes = self.nominal
        sites = self.sites
        if self.drive is not None:
            axes = axes.copy()
            sites = sites.copy()
            axes[self.drive.ids] = n
            sites[self.drive.ids] = self.drive.sites(n) - self.offset
        force = axes[active] * self.levels[active, None]
        return force.sum(0), np.cross(sites[active], force).sum(0)


class Hand:
    def __init__(self, base, unit, side, index, mother, cfg):
        self.u = unit
        self.cfg = cfg
        self.side = side
        self.id = index
        self.I = np.array(unit["inertia_local_kgm2"])
        self.mass = float(unit["mass_kg"])
        self.initial = np.array(unit["com_m"])
        self.mount = Rotation.from_quat(unit["rotation_wxyz"], scalar_first=True).as_matrix()
        self.omega0 = self.mount.T @ (np.array(unit["omega_world_deg_s"]) * D2R)
        self.seat = self.mount.T @ (np.array(unit["seat_world_m"]) - self.initial)
        self.socket = np.array(unit["seat_world_m"]) - mother.home
        fit = base.scan["mounts"][side]
        self.axis = np.asarray(fit["axis"])
        self.direction = self.mount @ self.axis
        self.insertion = fit["insertion_m"]
        self.guide = self.socket + self.direction * self.insertion
        self.eye = self.seat + self.axis * cfg.anchor_depth
        self.rest = cfg.anchor_depth - self.insertion
        self.range = cfg.length_limit
        self.radial_margin = fit["bore_radius_m"] - fit["pin_radius_m"]
        props, jets, B = components(base, side)
        self.jet = Vane(side, np.array([j.pos for j in jets]) - props["com"], B, cfg)
        self.route = Route(cfg, self.mass)
        side_axis = self.mount @ self.jet.basis[1] * (1 if side == "l" else -1)
        self.plane = np.column_stack([self.direction, side_axis])
        self.caught = False
        self.exited = False
        self.events = {}
        self.pull = 0.0
        self.accel = 0.0

    def observe(self, d, mother):
        j = self.id
        self.R = R = d.xmat[1 + j].reshape(3, 3)
        self.pos = x = d.qpos[7 * j : 7 * j + 3]
        self.vel = v = d.qvel[6 * j : 6 * j + 3]
        self.omega = w = d.qvel[6 * j + 3 : 6 * j + 6]
        self.payout = L = d.qpos[self.qdrum]
        self.speed = rate = d.qvel[self.vdrum]
        spin = R @ w
        end = x + R @ self.eye
        tip = mother.pos + mother.R @ self.guide
        delta = end - tip
        length = np.sqrt(delta @ delta)
        direction = delta / length
        u = v + cross(spin, end - x) - mother.vel - cross(mother.spin, tip - mother.pos)
        growth = float(direction @ u)
        T, D = line_force(length - L, growth - rate, self.cfg.stiffness, self.cfg.damping)
        ref = mother.pos + mother.R @ self.socket
        n = mother.R @ self.direction
        seat = x + R @ self.seat
        error = seat - ref
        speed = v + cross(spin, seat - x) - mother.vel - cross(mother.spin, seat - mother.pos)
        axial = float(n @ error)
        advance = float(n @ speed)
        return Reading(
            end,
            tip,
            direction,
            length,
            growth,
            T,
            D,
            0.5 * self.cfg.stiffness * max(0.0, length - L) ** 2,
            seat,
            error,
            speed,
            R @ self.mount.T @ mother.R.T,
            spin - mother.spin,
            axial,
            advance,
            float(np.sqrt(max(0.0, error @ error - axial**2))),
            float(np.sqrt(max(0.0, speed @ speed - advance**2))),
        )

    def gate(self, t, s, tick=True):
        """A soft guide engages only at the pin mouth after a real excursion."""
        c = self.cfg
        g = s.axial - self.insertion
        if not self.exited and g >= 0.0:
            self.exited = True
            self.events["clear_s"] = t
        if not self.exited or self.caught:
            return
        if tick and s.axial < 0.34 and s.advance < 0.0 and t >= self.route.retract:
            error = Rotation.from_matrix(s.rot).magnitude() / D2R
            spin = np.linalg.norm(s.spin) / D2R
            self.events.setdefault(
                "arrival",
                dict(
                    time_s=t,
                    axial_m=s.axial,
                    radial_m=s.radial,
                    closing_m_s=-s.advance,
                    tangent_m_s=s.tangent,
                    angle_deg=error,
                    spin_deg_s=spin,
                    tension_N=s.T,
                ),
            )
            if (
                c.collar
                and g >= 0.0
                and s.radial <= 0.045
                and error <= 2.0
                and spin <= 1.2
                and s.advance >= -0.75
                and s.tangent <= 0.06
                and s.T <= 1500.0
            ):
                self.caught = True
                self.events["capture_s"] = t
        if g <= 0.0 and s.advance < 0 and not self.caught:
            self.events["miss_s"] = t

    def wrench(self, s):
        tension = s.direction * s.T
        f = -tension
        tau = np.zeros(3)
        collar = np.zeros(3)
        if self.caught:
            # Equal forces at the same point plus opposite free couples.
            # The collar has finite force, torque and travel. It absorbs
            # relative velocity before the hard latch is permitted.
            collar = -69000.0 * s.delta - 61000.0 * s.velocity
            tau = -680000.0 * Rotation.from_matrix(s.rot).as_rotvec() - 310000.0 * s.spin
            assist = getattr(self, "assist", None)
            if assist is not None:
                collar += assist[0]
                tau += assist[1]
            collar *= min(1.0, 45000.0 / max(1.0, np.sqrt(collar @ collar)))
            tau *= min(1.0, 65000.0 / max(1.0, np.sqrt(tau @ tau)))
        return f, collar, tau

    def motor(self, s):
        c = self.cfg
        if self.caught:
            command = 4500.0 * (self.payout - self.rest) + 2100.0 * (self.speed - 0.80 * s.rate)
        else:
            # u>0 is hauling. Unloaded spin-up and haul-in use the same
            # bounded reversible motor. No length clamp or velocity reset.
            command = self.pull - c.drum_kg * self.accel
            if c.reel == "controlled":
                command += 4800.0 * (self.speed - s.rate) + 15000.0 * max(0.0, self.payout - s.length)
            if c.reel == "free":
                command = 0.0
        return min(c.drive_limit, max(-c.drive_limit, command))

    def ready(self, s):
        return (
            self.caught
            and np.linalg.norm(s.delta) < 5.0e-6
            and np.linalg.norm(s.velocity) < 1.0e-5
            and Rotation.from_matrix(s.rot).magnitude() < 5.0e-6
            and np.linalg.norm(s.spin) < 1.0e-5
            and abs(self.speed) < 0.00002
            and s.T < 1.0
        )


def reaction(mother, hands, readings):
    f = np.zeros(3)
    tau = np.zeros(3)
    for h, s in zip(hands, readings, strict=True):
        pull, collar, torque = h.wrench(s)
        f -= pull + collar
        tau -= cross(s.tip - mother.pos, pull) + cross(s.seat - mother.pos, collar) + torque
    return f, tau


class Coupled:
    """Hold only the physical commands between adjacent observations."""

    def __init__(self, cfg=None, dt=0.01):
        if cfg is None:
            cfg = Experiment()
        self.cfg = cfg
        self.dt = dt
        if not np.isfinite(dt) or dt <= 0.0 or cfg.timeout < dt:
            raise ValueError("A positive integration step must fit inside the flight")
        self.stride = round(PERIOD / dt)
        if self.stride < 1 or abs(self.stride * dt - PERIOD) > 1e-10:
            raise ValueError("Use an integral number of RK4 steps per tick")
        source = assemble("zeong_ms_wire", physical=True).plant
        start = dict(
            vehicle="zeong_ms_wire",
            limbs=dict(left_arm="locked", right_arm="locked"),
            joints={
                j.name: dict(angle_deg=float(q))
                for j, q in zip(source.joints, tuple(cfg.pose) * 2, strict=True)
            },
        )
        q = np.deg2rad([tuple(cfg.pose) * 2])
        self.before_clearance = source.clearance(q)
        self.after_clearance = assemble(
            "zeong_ms_wire_free_" + cfg.sides, physical=True
        ).plant.clearance(q)
        self.change = release(start, cfg.sides, cfg.kick, centering=cfg.centering)
        self.mother = M = Mother(self.change, cfg)
        self.hands = H = [
            Hand(source, self.change["units"][s], s, i + 1, M, cfg) for i, s in enumerate(cfg.sides)
        ]
        self.route = H[0].route
        self.m, self.d, self.xml = make_model(M, H, dt)
        for j, h in enumerate(H):
            h.qdrum = 7 * (len(H) + 1) + j
            h.vdrum = 6 * (len(H) + 1) + j
        # World P and H, external jet work, net drive work, positive drive
        # work, line dissipation, collar work, jet impulses, positive collar
        # work and tension impulses. All use RK4 quadrature.
        self.integrals = np.zeros(15 + len(H))
        self.factors = np.array([1.0, 2.0, 2.0, 1.0]) * dt / 6.0
        self.bodies = [M, *H]
        self.peak = np.zeros(5)
        self.bad_limit = None
        self.tick_ms = []
        self.sensors()

    def sensors(self):
        mj.mj_fwdPosition(self.m, self.d)
        self.mother.observe(self.d)
        return [h.observe(self.d, self.mother) for h in self.hands]

    def control(self, t, sensors):
        for h, s in zip(self.hands, sensors, strict=True):
            guidance(h, t, s)
        self.mother.control(*reaction(self.mother, self.hands, sensors))

    def stage(self, m, d):
        M = self.mother
        M.observe(d)
        hq = self.factors[self.substep]
        self.substep += 1
        fraction = np.clip((d.time - self.epoch) / PERIOD, 0.0, 1.0)
        f, tau = M.thrust(fraction)
        force = M.R @ f
        spin = M.R @ tau
        impulse = force.copy()
        angular = spin + cross(M.pos, force)
        jets = force @ M.vel + tau @ M.w
        integ = self.integrals
        integ[11] += hq * M.levels.sum()
        for j, h in enumerate(self.hands):
            s = h.observe(d, M)
            R = h.R
            cmd = h.motor(s)
            d.qfrc_applied[h.vdrum] = s.T - cmd
            fi, collar, couple = h.wrench(s)
            force -= fi + collar
            spin -= cross(s.tip - M.pos, fi) + cross(s.seat - M.pos, collar) + couple
            k = 6 * h.id
            motor = h.jet
            if motor.levels.any():
                F = motor.axes(fraction) * motor.levels[:, None]
                fext = R @ F.sum(0)
                text = np.cross(motor.arms, F).sum(0)
                impulse += fext
                angular += R @ text + cross(h.pos, fext)
                jets += fext @ h.vel + text @ h.omega
                integ[12] += hq * motor.levels.sum()
            else:
                fext = text = 0.0
            d.qfrc_applied[k : k + 3] = fi + collar + fext
            d.qfrc_applied[k + 3 : k + 6] = (
                R.T @ (cross(s.end - h.pos, fi) + cross(s.seat - h.pos, collar) + couple) + text
            )
            power = -cmd * h.speed
            capture = collar @ s.velocity + couple @ s.spin
            integ[7] += hq * power
            integ[8] += hq * max(power, 0.0)
            integ[9] += hq * s.dissipated
            integ[10] += hq * capture
            integ[13] += hq * max(capture, 0.0)
            integ[14] += hq * abs(power)
            integ[15 + j] += hq * s.T
            self.peak = np.maximum(
                self.peak,
                [s.T, abs(power), abs(h.speed), np.sqrt(collar @ collar), np.sqrt(couple @ couple)],
            )
            if s.T > h.cfg.tension_limit:
                self.bad_limit = "over tension"
            if abs(h.speed) > h.cfg.reel_speed:
                self.bad_limit = "reel overspeed"
            if not 0.0 < h.payout <= h.cfg.length_limit:
                self.bad_limit = "end of reel"
        d.qfrc_applied[:3] = force
        d.qfrc_applied[3:6] = M.R.T @ spin
        integ[:3] += hq * impulse
        integ[3:6] += hq * angular
        integ[6] += hq * jets

    def log(self, sensors):
        M = self.mother
        d = self.d
        q = d.qpos
        v = d.qvel
        P, H = np.zeros(3), np.zeros(3)
        energy = 0.0
        for i, b in enumerate(self.bodies):
            p = v[i * 6 : i * 6 + 3] * b.mass
            w = v[i * 6 + 3 : i * 6 + 6]
            h = b.I @ w
            P += p
            H += b.R @ h + cross(q[7 * i : 7 * i + 3], p)
            energy += 0.5 * (p @ v[6 * i : 6 * i + 3] + w @ h)
        base = q[:7].copy()
        base[:3] -= M.R @ M.offset
        raw = v[:6].copy()
        raw[:3] -= M.R @ cross(M.w, M.offset)
        phase = np.clip((d.time - self.epoch) / PERIOD, 0.0, 1.0)
        row = dict(
            t=d.time,
            qpos=np.r_[base, M.craft.measured],
            qvel=np.r_[raw, np.zeros(6)],
            com=M.pos.copy(),
            velocity=M.vel.copy(),
            P=P,
            H=H,
            integrals=self.integrals.copy(),
            u=M.levels.copy(),
            load_moment=M.last_moment.copy(),
        )
        if M.drive:
            row["gimbal"] = M.drive.set_at(phase).copy()
            row["lip"] = M.drive.sites(row["gimbal"])
        for h, s in zip(self.hands, sensors, strict=True):
            i = h.id
            energy += 0.5 * h.cfg.drum_kg * h.speed**2 + s.rope_energy
            pull, collar, couple = h.wrench(s)
            fields = dict(
                pod=q[7 * i : 7 * i + 7].copy(),
                vel=v[6 * i : 6 * i + 6].copy(),
                tip=s.tip,
                end=s.end,
                seat=s.seat,
                axial=s.axial,
                radial=s.radial,
                advance=s.advance,
                tangent=s.tangent,
                angle=Rotation.from_matrix(s.rot).magnitude() / D2R,
                omega=np.linalg.norm(s.spin) / D2R,
                range=s.length,
                rate=s.rate,
                line=h.payout,
                speed=h.speed,
                tension=s.T,
                motor=h.motor(s),
                pull=h.pull,
                caught=h.caught,
                collar=collar,
                couple=couple,
                forces=h.jet.levels.copy(),
                axes=h.jet.axes(phase),
            )
            row.update({key + "_" + h.side: value for key, value in fields.items()})
        row["energy"] = energy
        return row

    def run(self, *, trace=None, until=None):
        if self.d.time != 0 or self.tick_ms:
            raise ValueError("Start a fresh Coupled flight")
        if until is not None and (not np.isfinite(until) or until < self.dt):
            raise ValueError("Trace must include an integration step")
        c = self.cfg
        H = self.hands
        log = []
        self.epoch = 0.0
        self.reason = "timeout"
        n = round((until or c.timeout) / self.dt)
        with _CALLBACK_LOCK:
            old = mj.get_mjcb_control()
            try:
                mj.set_mjcb_control(self.stage)
                for i in range(n + 1):
                    t = i * self.dt
                    sensors = self.sensors()
                    for h, s in zip(H, sensors, strict=True):
                        h.gate(t, s, i % self.stride == 0)
                    fail = next((h for h in H if "miss_s" in h.events), None)
                    if i % self.stride == 0:
                        begin = perf_counter()
                        self.epoch = self.d.time
                        self.control(t, sensors)
                        self.tick_ms.append(1000.0 * (perf_counter() - begin))
                    row = self.log(sensors)
                    log.append(row)
                    if trace is not None:
                        trace(i, row)
                    if fail is not None:
                        self.reason = "capture rejected"
                        break
                    if self.bad_limit is not None:
                        self.reason = self.bad_limit
                        break
                    if any(h.payout <= 0.0 or h.payout > c.length_limit for h in H):
                        self.reason = "end of reel"
                        break
                    if i % self.stride == 0 and all(h.ready(s) for h, s in zip(H, sensors, strict=True)):
                        self.reason = "ready"
                        break
                    if i == n:
                        break
                    self.substep = 0
                    mj.mj_step(self.m, self.d)
                    if self.substep != 4 or self.d.warning.number.any():
                        raise ArithmeticError("RK4 stage or MuJoCo warning")
            finally:
                mj.set_mjcb_control(old)
        log[-1]["u"].fill(0.0)
        for h in self.hands:
            log[-1]["forces_" + h.side].fill(0.0)
        return {k: np.stack([a[k] for a in log]) for k in log[0]}


def stats(sim, z):
    g = z["integrals"]
    P = z["P"] - z["P"][0] - g[:, :3]
    H = z["H"] - z["H"][0] - g[:, 3:6]
    E = z["energy"] - z["energy"][0] - g[:, 6] - g[:, 7] + g[:, 9] - g[:, 10]

    def norm(a):
        return np.linalg.norm(a, axis=1)

    M = sim.mother
    r = M.r
    q = z["qpos"]
    angle = Rotation.from_quat(q[:, 3:7], scalar_first=True).magnitude() / D2R
    settled = (z["t"] >= sim.route.start) & (z["t"] <= sim.route.end)
    post = z["t"] >= sim.route.end
    peak_jet = max(
        float((z["u"] / np.maximum(1.0, r.caps)).max()), float(z["u"][:, r.aux].sum(1).max() / r.bank)
    )
    if M.drive:
        vector_report = M.drive.audit(z)
    else:
        vector_report = None
    return dict(
        status=sim.reason,
        duration_s=float(z["t"][-1]),
        step_s=sim.dt,
        before_clearance_m=sim.before_clearance,
        after_clearance_m=sim.after_clearance,
        control_ms_p50=float(np.median(sim.tick_ms)),
        control_ms_p95=float(np.percentile(sim.tick_ms, 95)),
        control_ms_max=float(max(sim.tick_ms)),
        initial_payout_energy_J=float(z["energy"][0] - sim.change["separation_work_J"]),
        schedule_s={k: getattr(sim.route, k) for k in ("start", "hold", "retract", "align", "end")},
        peak_P_error_Ns=float(norm(P).max()),
        peak_H_error_Nms=float(norm(H).max()),
        peak_energy_error_J=float(abs(E).max()),
        initial_energy_J=float(z["energy"][0]),
        jet_work_J=float(g[-1, 6]),
        net_reel_J=float(g[-1, 7]),
        reel_input_J=float(g[-1, 8]),
        reel_absorbed_J=float(g[-1, 8] - g[-1, 7]),
        line_heat_J=float(g[-1, 9]),
        net_collar_J=float(g[-1, 10]),
        collar_input_J=float(g[-1, 13]),
        mother_fuel_kg=float(g[-1, 11] / (G0 * ISP)),
        hand_fuel_kg=float(g[-1, 12] / (G0 * ISP)),
        total_fuel_kg=float(g[-1, 11:13].sum() / (G0 * ISP)),
        max_tension_N=float(sim.peak[0]),
        max_reel_W=float(sim.peak[1]),
        max_reel_m_s=float(sim.peak[2]),
        max_collar_N=float(sim.peak[3]),
        max_collar_Nm=float(sim.peak[4]),
        max_mother_deg=float(angle.max()),
        rms_mother_deg=float(np.sqrt(np.mean(angle**2))),
        manoeuvre_peak_deg=float(np.max(angle[settled])) if settled.any() else None,
        final_approach_peak_deg=float(np.max(angle[post])) if post.any() else None,
        max_omega_deg_s=float(norm(z["qvel"][:, 3:6]).max() / D2R),
        max_displacement_m=float(norm(z["com"] - z["com"][0]).max()),
        final_angle_deg=float(angle[-1]),
        final_omega_deg_s=float(norm(z["qvel"][:, 3:6])[-1] / D2R),
        final_speed_m_s=float(norm(z["velocity"])[-1]),
        peak_jet_fraction=peak_jet,
        saturated_ticks=M.saturated,
        gimbal=vector_report,
        port_names=r.names,
        hands={h.side: h.events for h in sim.hands},
    )
