# main.py  -  PuppetEngine: Procedural Physics & Tactical TPS Action Sandbox
# Controls:
#   Mouse Move         : Free Look (360° Horizontal + Full Vertical Pitch)
#   Left Click (Hold)  : Continuous Full-Auto (Rifle) / Semi-Auto (Pistol/Shotgun)
#   Right Click / E    : Pick Up Weapon or Crate / Take Ammo
#   Mouse Scroll       : Cycle Weapons (Forward/Backward)
#   + / - Buttons      : Cycle Weapons (Next/Previous)
#   1, 2, 3            : Direct Weapon Select (1: Pistol, 2: Rifle, 3: Shotgun)
#   V Key              : Toggle 3 Camera Zoom Angles (Close, Normal, Wide)
#   R                  : Reload Active Weapon
#   WASD / Arrows      : Run & Tactical Strafe
#   SHIFT              : Sprint Boost
#   SPACE              : Jump
#   H                  : Toggle Ice Mode
#   TAB                : Toggle Mouse Cursor Lock
#   ESC                : Quit
import sys, math, random, pathlib
from collections import deque
from direct.showbase.ShowBase import ShowBase
from panda3d.core import (Vec3, Vec4, Point3, Filename, DirectionalLight, AmbientLight,
                           PointLight, CardMaker, LineSegs, AntialiasAttrib,
                           loadPrcFileData, TextNode, KeyboardButton,
                           WindowProperties, MouseButton, BitMask32)
from panda3d.bullet import BulletWorld, BulletPlaneShape, BulletRigidBodyNode, BulletBoxShape
from direct.gui.OnscreenText import OnscreenText

from physics_constants import *
from physics_math import (SpringDamper1D, SpringDamper3D, CameraTraumaSystem,
                          calculate_off_center_torque, HitStopManager,
                          calculate_ricochet_reflection, calculate_radial_explosion_impulse,
                          is_bad_vec3, sanitize_vec3)
from character import PuppetCharacter, box_normalize_to_circle
from props import (InteractiveCrate, BowlingPin, GunWeapon, SpentCasing,
                   ThrowableFragGrenade, ExplosiveBarrel, GrenadePickup)

loadPrcFileData("", "window-title PuppetEngine - Pure Python TPS & Physics Sandbox")
loadPrcFileData("", "win-size 1280 720")
loadPrcFileData("", "sync-video 1")
loadPrcFileData("", "bullet-filter-algorithm groups-mask")
loadPrcFileData("", "bullet-solver-iterations 12")
loadPrcFileData("", "bullet-split-impulse true")


class PooledBulletTracer:
    def __init__(self, root, unit_geom):
        self.np = root.attachNewNode(unit_geom)
        self.np.hide()
        self.life = 0.0

    def spawn(self, p_from, p_to):
        self.life = 0.07
        diff = p_to - p_from
        dist = diff.length()
        if dist > 0.001:
            self.np.setPos(p_from)
            self.np.lookAt(p_to)
            self.np.setScale(1.0, dist, 1.0)
            self.np.setColorScale(1.0, 0.75, 0.20, 1.0)
            self.np.show()
        else:
            self.np.hide()

    def update(self, dt):
        if self.life > 0.0:
            self.life -= dt
            if self.life <= 0.0:
                self.np.hide()
                return False
            return True
        return False


class PooledMuzzleFlash:
    def __init__(self, root, sphere_proto):
        self.np = sphere_proto.copyTo(root) if sphere_proto else root.attachNewNode("flash")
        self.np.hide()
        self.life = 0.0

    def spawn(self, pos):
        self.life = 0.04
        self.np.setPos(pos)
        self.np.setScale(0.12)
        self.np.setColorScale(1.0, 0.90, 0.30, 1.0)
        self.np.show()

    def update(self, dt):
        if self.life > 0.0:
            self.life -= dt
            if self.life <= 0.0:
                self.np.hide()
                return False
            return True
        return False


class PooledDustPuff:
    def __init__(self, root, sphere_proto):
        self.np = sphere_proto.copyTo(root) if sphere_proto else root.attachNewNode("dust")
        self.np.hide()
        self.life = 0.0
        self.max_life = 0.35

    def spawn(self, pos):
        self.life = 0.35
        self.max_life = 0.35
        self.np.setPos(*pos)
        self.np.setScale(0.08)
        self.np.setColorScale(0.9, 0.9, 0.9, 0.6)
        self.np.show()

    def update(self, dt):
        if self.life > 0.0:
            self.life -= dt
            if self.life <= 0.0:
                self.np.hide()
                return False
            progress = 1.0 - (self.life / self.max_life)
            scale = 0.08 + progress * 0.22
            alpha = (self.life / self.max_life) * 0.6
            self.np.setScale(scale)
            self.np.setColorScale(0.9, 0.9, 0.9, alpha)
            return True
        return False


class PooledSpark:
    def __init__(self, root, unit_geom):
        self.np = root.attachNewNode(unit_geom)
        self.np.hide()
        self.pos = Point3(0, 0, 0)
        self.vel = Vec3(0, 0, 0)
        self.life = 0.0
        self.max_life = 0.25

    def spawn(self, pos, vel, life=0.25):
        self.pos = Point3(pos)
        self.vel = Vec3(vel)
        self.life = life
        self.max_life = life
        self.np.setPos(self.pos)
        if self.vel.lengthSquared() > 0.001:
            self.np.lookAt(self.pos - self.vel)
            self.np.setScale(1.0, max(0.01, self.vel.length() * 0.02), 1.0)
        self.np.setColorScale(1.0, 0.85, 0.35, 1.0)
        self.np.show()

    def update(self, dt):
        if self.life <= 0.0:
            return False
        self.life -= dt
        if self.life <= 0.0:
            self.np.hide()
            return False

        # Gravity and bounce
        self.vel.z += GRAVITY * 1.4 * dt
        new_pos = self.pos + self.vel * dt
        if new_pos.z < 0.01:
            new_pos.z = 0.01
            self.vel.z = -self.vel.z * 0.35
            self.vel.x *= 0.65
            self.vel.y *= 0.65
        self.pos = new_pos

        alpha = max(0.0, self.life / self.max_life)
        self.np.setPos(self.pos)
        if self.vel.lengthSquared() > 0.001:
            self.np.lookAt(self.pos - self.vel)
            self.np.setScale(1.0, max(0.01, self.vel.length() * 0.02), 1.0)
        self.np.setColorScale(1.0, 0.82 * alpha + 0.15, 0.20 * alpha, alpha)
        return True


class PooledExplosionFireball:
    def __init__(self, root, sphere_proto):
        self.np = sphere_proto.copyTo(root) if sphere_proto else root.attachNewNode("fireball")
        self.np.hide()
        self.life = 0.0
        self.max_life = 0.45
        self.max_radius = 1.8

    def spawn(self, pos, radius=1.8):
        self.life = 0.45
        self.max_life = 0.45
        self.max_radius = radius
        self.np.setPos(pos)
        self.np.setScale(0.2)
        self.np.setColorScale(1.0, 0.95, 0.8, 1.0)
        self.np.show()

    def update(self, dt):
        if self.life <= 0.0:
            return False
        self.life -= dt
        if self.life <= 0.0:
            self.np.hide()
            return False
        progress = 1.0 - (self.life / self.max_life)
        scale = 0.2 + (self.max_radius - 0.2) * (progress ** 0.6)
        self.np.setScale(scale)
        if progress < 0.3:
            r = 1.0; g = 0.95 - progress * 1.5; b = 0.6 - progress * 1.5; a = 0.95
        else:
            p2 = (progress - 0.3) / 0.7
            r = 0.9 * (1.0 - p2) + 0.15 * p2
            g = 0.4 * (1.0 - p2) + 0.15 * p2
            b = 0.1 * (1.0 - p2) + 0.15 * p2
            a = max(0.0, 0.95 * (1.0 - p2))
        self.np.setColorScale(r, g, b, a)
        return True


class VFXManager:
    """
    Zero-Allocation High-Performance Particle & VFX Engine:
    Pre-allocates bounded NodePath pools for sparks, dust, tracers, flashes, and fireballs.
    Recycles instances via fast show/hide state switches without creating or destroying
    Panda3D GeomNodes at runtime.
    """
    def __init__(self, render, loader):
        self.render = render
        self.loader = loader

        # Shared static prototypes
        ls_spark = LineSegs("unit_spark")
        ls_spark.setColor(1, 1, 1, 1)
        ls_spark.setThickness(2.0)
        ls_spark.moveTo(0, 0, 0)
        ls_spark.drawTo(0, -1.0, 0)
        self.unit_spark_geom = ls_spark.create()

        ls_tracer = LineSegs("unit_tracer")
        ls_tracer.setColor(1, 1, 1, 1)
        ls_tracer.setThickness(3.0)
        ls_tracer.moveTo(0, 0, 0)
        ls_tracer.drawTo(0, 1.0, 0)
        self.unit_tracer_geom = ls_tracer.create()

        self.sphere_proto = loader.loadModel("models/misc/sphere") if loader else None

        self.vfx_root = render.attachNewNode("vfx_root")
        self.vfx_root.setShaderOff()
        self.vfx_root.setLightOff()

        # Spark Pool
        self.sparks = [PooledSpark(self.vfx_root, self.unit_spark_geom) for _ in range(MAX_ACTIVE_SPARKS)]
        self.free_sparks = list(self.sparks)
        self.active_sparks = deque()

        # Dust Pool
        self.dust = [PooledDustPuff(self.vfx_root, self.sphere_proto) for _ in range(MAX_ACTIVE_DUST)] if self.sphere_proto else []
        self.free_dust = list(self.dust)
        self.active_dust = deque()

        # Tracer Pool
        self.tracers = [PooledBulletTracer(self.vfx_root, self.unit_tracer_geom) for _ in range(MAX_ACTIVE_TRACERS)]
        self.free_tracers = list(self.tracers)
        self.active_tracers = deque()

        # Muzzle Flash Pool
        self.flashes = [PooledMuzzleFlash(self.vfx_root, self.sphere_proto) for _ in range(MAX_ACTIVE_FLASHES)] if self.sphere_proto else []
        self.free_flashes = list(self.flashes)
        self.active_flashes = deque()

        # Fireball Pool
        self.fireballs = [PooledExplosionFireball(self.vfx_root, self.sphere_proto) for _ in range(MAX_ACTIVE_FIREBALLS)] if self.sphere_proto else []
        self.free_fireballs = list(self.fireballs)
        self.active_fireballs = deque()

    def spawn_spark(self, pos, vel, life=0.25):
        if self.free_sparks:
            s = self.free_sparks.pop()
        elif self.active_sparks:
            s = self.active_sparks.popleft()
        else:
            return
        s.spawn(pos, vel, life)
        self.active_sparks.append(s)

    def spawn_dust(self, pos):
        if not self.dust:
            return
        if self.free_dust:
            d = self.free_dust.pop()
        elif self.active_dust:
            d = self.active_dust.popleft()
        else:
            return
        d.spawn(pos)
        self.active_dust.append(d)

    def spawn_tracer(self, p_from, p_to):
        if self.free_tracers:
            t = self.free_tracers.pop()
        elif self.active_tracers:
            t = self.active_tracers.popleft()
        else:
            return
        t.spawn(p_from, p_to)
        self.active_tracers.append(t)

    def spawn_flash(self, pos):
        if not self.flashes:
            return
        if self.free_flashes:
            f = self.free_flashes.pop()
        elif self.active_flashes:
            f = self.active_flashes.popleft()
        else:
            return
        f.spawn(pos)
        self.active_flashes.append(f)

    def spawn_fireball(self, pos, radius=1.8):
        if not self.fireballs:
            return
        if self.free_fireballs:
            fb = self.free_fireballs.pop()
        elif self.active_fireballs:
            fb = self.active_fireballs.popleft()
        else:
            return
        fb.spawn(pos, radius)
        self.active_fireballs.append(fb)

    def update(self, dt):
        """Update all active VFX pools."""
        for pool_name in ('sparks', 'dust', 'tracers', 'flashes', 'fireballs'):
            active = getattr(self, f'active_{pool_name}')
            free = getattr(self, f'free_{pool_name}')
            kept = deque()
            for item in active:
                if item.update(dt):
                    kept.append(item)
                else:
                    free.append(item)
            active.clear()
            active.extend(kept)

    def destroy(self):
        if getattr(self, "vfx_root", None) and not self.vfx_root.isEmpty():
            self.vfx_root.removeNode()


class SoundBank:
    """Multiple voices per clip so full-auto fire does not cut itself off."""
    def __init__(self, loader, path, voices=SFX_VOICE_COUNT):
        self.voices = []
        for _ in range(max(1, voices)):
            snd = loader.loadSfx(path)
            if snd:
                self.voices.append(snd)
        self.idx = 0

    def play(self, rate=1.0, volume=1.0):
        if not self.voices:
            return
        snd = self.voices[self.idx]
        self.idx = (self.idx + 1) % len(self.voices)
        try:
            snd.setPlayRate(rate)
            snd.setVolume(max(0.0, min(1.0, volume)))
        except Exception:
            pass
        snd.play()


class DynamicFlashLight:
    """
    Zero-Hitch Dynamic Flash Point Light (adapted from A3P Light pooling):
    Reuses a persistent PointLight attached to render. Flash events trigger
    instant intensity leaps with exponential decay without causing Panda3D
    to recompile runtime GLSL shaders.
    """
    def __init__(self, render):
        self.plight = PointLight("dynamic_flash_light")
        self.plight.setColor(Vec4(0, 0, 0, 1))
        self.plight.setAttenuation(Vec3(0, 0, 0.05))
        self.np = render.attachNewNode(self.plight)
        render.setLight(self.np)
        self.intensity = 0.0
        self.base_color = Vec4(1.0, 0.75, 0.3, 1)

    def trigger(self, pos, color=None, intensity=1.0):
        if color is None:
            color = Vec4(1.0, 0.8, 0.35, 1)
        self.np.setPos(pos)
        self.base_color = color
        self.intensity = intensity
        self.plight.setColor(self.base_color * self.intensity)

    def update(self, dt):
        if self.intensity > 0.001:
            self.intensity = max(0.0, self.intensity - dt * 9.5)
            self.plight.setColor(self.base_color * self.intensity)
        elif self.intensity != 0.0:
            self.intensity = 0.0
            self.plight.setColor(Vec4(0, 0, 0, 1))


class PuppetEngine(ShowBase):

    def __init__(self):
        super().__init__()
        self.disableMouse()
        self.setBackgroundColor(0.14, 0.17, 0.24, 1)
        self.render.setAntialias(AntialiasAttrib.MAuto)
        self.render.setShaderAuto()

        self.bullet = BulletWorld()
        self.bullet.setGravity(Vec3(0, 0, GRAVITY))

        # Bullet Broadphase Collision Filtering Matrix:
        # Ground collides with everything
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GROUND, COLLISION_GROUP_CHAR, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GROUND, COLLISION_GROUP_PROP, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GROUND, COLLISION_GROUP_WEAPON, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GROUND, COLLISION_GROUP_GRENADE, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GROUND, COLLISION_GROUP_HELD, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GROUND, COLLISION_GROUP_DEBRIS, True)

        # Character collides with Ground and Props
        # WEAPONS, GRENADES, HELD PROPS, AND DEBRIS NEVER COLLIDE WITH THE CHARACTER!
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_CHAR, COLLISION_GROUP_PROP, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_CHAR, COLLISION_GROUP_WEAPON, False)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_CHAR, COLLISION_GROUP_GRENADE, False)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_CHAR, COLLISION_GROUP_HELD, False)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_CHAR, COLLISION_GROUP_DEBRIS, False)

        # Props collide with Props, Weapons, Grenades, and Held objects
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_PROP, COLLISION_GROUP_PROP, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_PROP, COLLISION_GROUP_WEAPON, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_PROP, COLLISION_GROUP_GRENADE, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_PROP, COLLISION_GROUP_HELD, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_PROP, COLLISION_GROUP_DEBRIS, True)

        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_WEAPON, COLLISION_GROUP_WEAPON, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_WEAPON, COLLISION_GROUP_GRENADE, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_WEAPON, COLLISION_GROUP_HELD, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_WEAPON, COLLISION_GROUP_DEBRIS, False)

        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GRENADE, COLLISION_GROUP_GRENADE, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GRENADE, COLLISION_GROUP_HELD, True)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_GRENADE, COLLISION_GROUP_DEBRIS, False)

        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_HELD, COLLISION_GROUP_HELD, False)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_HELD, COLLISION_GROUP_DEBRIS, False)
        self.bullet.setGroupCollisionFlag(COLLISION_GROUP_DEBRIS, COLLISION_GROUP_DEBRIS, False)

        self._make_ground()
        self._make_lights()

        self.sounds = {}
        sfx_dir = pathlib.Path(__file__).parent / "sfx"
        sound_names = (
            "punch_whoosh", "punch_hit", "jump", "throw", "stun",
            "pistol_shot", "rifle_shot", "shotgun_shot", "reload", "gun_pickup",
            "ricochet1", "ricochet2", "ricochet3", "grenade", "grenade-bounce",
            "large-explosion", "large-explosion2", "gun_shot", "laser_pew"
        )
        overlap_sounds = {
            "pistol_shot", "rifle_shot", "shotgun_shot", "ricochet1", "ricochet2",
            "ricochet3", "punch_hit", "large-explosion", "large-explosion2", "grenade"
        }
        for sfx_name in sound_names:
            for ext in (".wav", ".ogg"):
                p = (sfx_dir / f"{sfx_name}{ext}").resolve()
                if p.exists():
                    fn = Filename.fromOsSpecific(str(p))
                    voices = SFX_VOICE_COUNT if sfx_name in overlap_sounds else 2
                    bank = SoundBank(self.loader, fn, voices=voices)
                    if bank.voices:
                        self.sounds[sfx_name] = bank
                        break

        # High-performance zero-allocation particle and VFX manager
        self.vfx = VFXManager(self.render, self.loader)

        # ── Puppet Character ──
        self.puppet = PuppetCharacter(self.bullet, self.render, self.loader, (0, 0, 0))
        self.puppet.set_dust_callback(self.spawn_dust)
        self.puppet.set_sfx_callback(self.play_sfx)
        self.puppet.set_shoot_callback(self._execute_bullet_fire)
        self.puppet.set_casing_callback(self._eject_casing)
        self.puppet.set_grenade_callback(self._spawn_grenade)

        self.props = []
        self._props_dirty = True
        self._spawn_props()
        self._node_to_prop = {}
        self._rebuild_prop_lookup()

        self.casings    = deque()
        self.grenades   = []
        self.paused     = False
        self._gamepad   = None
        self._init_gamepad()

        cm = CardMaker("shadow")
        cm.setFrame(-0.35, 0.35, -0.35, 0.35)
        self.shadow_np = self.render.attachNewNode(cm.generate())
        self.shadow_np.setP(-90)
        self.shadow_np.setColor(0.08, 0.16, 0.08, 0.6)
        self.shadow_np.setPos(0, 0, 0.004)

        # 3-Stage Camera Zoom Presets (V Key)
        self.cam_zoom_presets = [4.2, 7.0, 11.5]
        self.cam_zoom_index   = 1
        self.cam_target_dist  = self.cam_zoom_presets[self.cam_zoom_index]
        self.cam_dist         = self.cam_target_dist

        self.cam_yaw          = 180.0
        self.cam_pitch        = 15.0
        self.shoulder_x       = 0.0
        self.mouse_locked     = True
        self.current_3d_target = Point3(0, 10, 1)
        self._prev_prompt_text = ""
        self._prev_hud_text = ""

        # Exact 2nd-order camera spring-damper stabilizers & Non-linear Trauma Shake
        self.cam_pos_spring  = SpringDamper3D((0.0, 0.0, 0.0), omega=SPRING_OMEGA_CAM, zeta=SPRING_ZETA_CAM)
        self.cam_fov_spring  = SpringDamper1D(CAM_FOV_BASE, omega=12.0, zeta=1.0)
        self.trauma_system   = CameraTraumaSystem(decay_rate=1.8, max_yaw=2.2, max_pitch=2.8, max_roll=1.6)
        self.hit_stop        = HitStopManager()

        self.cam_pivot = self.render.attachNewNode("cam_pivot")
        self.cam_pitch_pivot = self.cam_pivot.attachNewNode("cam_pitch_pivot")
        if self.camera:
            self.camera.reparentTo(self.cam_pitch_pivot)
            self.camera.setPos(0, -self.cam_dist, 0.20)
            self.camera.lookAt(Point3(0, 0, 0.20))

        self._set_mouse_lock(True)
        self._bind_actions()

        self.crosshair = OnscreenText(
            text="+", pos=(0, 0.005), scale=0.065, fg=(1, 1, 0.2, 0.95),
            align=TextNode.ACenter, mayChange=True)
        self.crosshair.hide()

        self.prompt_text = OnscreenText(
            text="", pos=(0, -0.22), scale=0.046, fg=(1.0, 0.95, 0.3, 1.0),
            shadow=(0, 0, 0, 0.8), align=TextNode.ACenter, mayChange=True)

        self.hud_ammo = OnscreenText(
            text="[UNARMED] (PUNCH)", pos=(0.90, -0.86), scale=0.048, fg=(1, 1, 1, 0.95),
            shadow=(0, 0, 0, 0.8), align=TextNode.ARight, mayChange=True)

        self.hud_hp = OnscreenText(
            text="HP 100", pos=(-0.90, -0.86), scale=0.048, fg=(0.55, 1.0, 0.55, 0.95),
            shadow=(0, 0, 0, 0.8), align=TextNode.ALeft, mayChange=True)

        self.hud_slots = OnscreenText(
            text="[1] Pistol  |  [2] Assault Rifle  |  [3] Scatter Shotgun  |  [Q] Drop",
            pos=(0, -0.88), scale=0.034, fg=(0.7, 0.85, 1.0, 0.90),
            align=TextNode.ACenter, mayChange=True)

        OnscreenText(
            text="Mouse: Look | LMB: Shoot/Punch | G: Frag | Q: Drop Gun | Space: Jump/Kick | P: Pause | Wheel: Switch | V: Zoom | R: Reload",
            pos=(0, -0.95), scale=0.030, fg=(0.9, 0.9, 0.9, 0.85),
            align=TextNode.ACenter, mayChange=False)

        self.pause_text = OnscreenText(
            text="PAUSED  [P]", pos=(0, 0.08), scale=0.08, fg=(1.0, 0.92, 0.35, 1),
            shadow=(0, 0, 0, 0.85), align=TextNode.ACenter, mayChange=True)
        self.pause_text.hide()

        self._prev_prompt_text = ""
        self._prev_hud_text = ""
        self._prev_hp_text = ""

        self.taskMgr.add(self._update, "update")

    def _set_mouse_lock(self, lock):
        self.mouse_locked = lock
        props = WindowProperties()
        props.setCursorHidden(lock)
        if hasattr(self.win, "requestProperties"):
            self.win.requestProperties(props)

    def play_sfx(self, name, pos=None):
        if name not in self.sounds:
            if name == "pistol_shot" and "gun_shot" in self.sounds:
                name = "gun_shot"
            else:
                return
        volume = 1.0
        if pos is not None and not is_bad_vec3(pos):
            try:
                listener = self.puppet.get_torso_pos() if hasattr(self, "puppet") else Point3(0, 0, 0)
                dist = (sanitize_vec3(pos) - listener).length()
                volume = max(0.08, min(1.0, 1.0 / (1.0 + dist * SFX_ATTENUATION)))
            except Exception:
                volume = 1.0
        self.sounds[name].play(rate=random.uniform(0.96, 1.04), volume=volume)

    def spawn_dust(self, pos):
        self.vfx.spawn_dust(pos)

    def _cycle_camera_zoom(self):
        if self.paused:
            return
        self.cam_zoom_index = (self.cam_zoom_index + 1) % len(self.cam_zoom_presets)
        self.cam_target_dist = self.cam_zoom_presets[self.cam_zoom_index]

    def _eject_casing(self, muzzle_pos, fwd, is_shotgun):
        while len(self.casings) >= MAX_ACTIVE_CASINGS:
            oldest = self.casings.popleft()
            oldest.destroy()
        rgt = Vec3(fwd.y, -fwd.x, 0)
        up  = Vec3(0, 0, 1)
        casing = SpentCasing(self.bullet, self.render, self.loader, muzzle_pos, fwd, rgt, up, is_shotgun)
        self.casings.append(casing)

    def _execute_bullet_fire(self, muzzle_pos, target_3d_point, bullet_force):
        p_from = Point3(muzzle_pos.x, muzzle_pos.y, muzzle_pos.z)
        bullet_diff = target_3d_point - p_from
        if bullet_diff.lengthSquared() < 0.001:
            bullet_dir = Vec3(0, 1, 0)
        else:
            bullet_dir = bullet_diff.normalized()
        p_to = Point3(p_from + bullet_dir * 100.0)

        self.vfx.spawn_flash(p_from)

        active_gun = self.puppet.get_active_gun()
        if active_gun:
            t_amt = 0.10 if active_gun.weapon_type == "pistol" else (0.14 if active_gun.weapon_type == "rifle" else 0.35)
            self.trauma_system.add_trauma(t_amt)

        result = self.bullet.rayTestClosest(p_from, p_to, BitMask32(RAY_MASK_COMBAT))
        if result.hasHit():
            hit_node = result.getNode()
            if hit_node == self.puppet.physics_body:
                # Ignore self collision from muzzle offset
                self.vfx.spawn_tracer(p_from, p_to)
                return

            hit_pos = result.getHitPos()
            hit_norm = result.getHitNormal()
            self.vfx.spawn_tracer(p_from, hit_pos)
            self.spawn_dust(hit_pos)

            # Directional kinetic spark burst along surface reflection (A3P inspired)
            num_sparks = random.randint(7, 14)
            for _ in range(num_sparks):
                refl_dir = calculate_ricochet_reflection(bullet_dir, hit_norm, spread=0.35)
                s_vel = refl_dir * random.uniform(8.0, 18.0) + Vec3(0, 0, random.uniform(1.0, 3.5))
                self.vfx.spawn_spark(hit_pos, s_vel, life=random.uniform(0.18, 0.32))

            # Authentic bullet ricochet audio
            if random.random() < 0.40:
                ric_keys = [k for k in ("ricochet1", "ricochet2", "ricochet3") if k in self.sounds]
                if ric_keys:
                    self.play_sfx(random.choice(ric_keys), hit_pos)

            hit_prop_matched = False
            prop = self._node_to_prop.get(hit_node)
            if prop:
                impulse = bullet_dir * bullet_force + Vec3(0, 0, 4.5)
                prop.apply_impulse(impulse, hit_pos)
                if hasattr(prop, "take_damage"):
                    prop.take_damage(bullet_force * 0.65, hit_pos)
                self.play_sfx("punch_hit", hit_pos)
                self.hit_stop.trigger(0.038)
                hit_prop_matched = True

            if not hit_prop_matched and isinstance(hit_node, BulletRigidBodyNode) and hit_node.getMass() > 0:
                impulse = bullet_dir * bullet_force + Vec3(0, 0, 4.5)
                hit_node.setActive(True)
                hit_node.applyCentralImpulse(impulse)
                body_pos = hit_node.getTransform().getPos()
                torque = calculate_off_center_torque(hit_pos, body_pos, impulse, max_lever_arm=0.25)
                hit_node.applyTorqueImpulse(torque)
                ang_v = hit_node.getAngularVelocity()
                if ang_v.lengthSquared() > MAX_ANGULAR_VELOCITY * MAX_ANGULAR_VELOCITY:
                    hit_node.setAngularVelocity(ang_v.normalized() * MAX_ANGULAR_VELOCITY)
                self.play_sfx("punch_hit", hit_pos)
                self.hit_stop.trigger(0.038)
        else:
            self.vfx.spawn_tracer(p_from, p_to)

    def trigger_explosion(self, blast_pos, radius=7.5, max_force=65.0, trauma=0.55, source_obj=None):
        """
        Radial shockwave detonation engine (adapted from A3P entityGroup.explode):
        - Applies inverse-distance impulse and upward kinetic lift to all nearby props.
        - Triggers camera screen trauma, micro-freeze hitstop, fireball VFX, and spark showers.
        """
        sfx_candidates = [k for k in ("large-explosion", "large-explosion2", "grenade") if k in self.sounds]
        if sfx_candidates:
            self.play_sfx(random.choice(sfx_candidates), blast_pos)
        else:
            self.play_sfx("punch_hit", blast_pos)

        self.trauma_system.add_trauma(trauma)
        self.hit_stop.trigger(0.065)

        if hasattr(self, "flash_light"):
            self.flash_light.trigger(blast_pos, Vec4(1.0, 0.70, 0.25, 1), intensity=3.5)

        self.vfx.spawn_fireball(blast_pos, radius=radius * 0.35)
        for _ in range(8):
            offset = Vec3(random.uniform(-0.6, 0.6), random.uniform(-0.6, 0.6), random.uniform(0.1, 0.8))
            self.vfx.spawn_dust(blast_pos + offset)

        for _ in range(24):
            rand_dir = Vec3(random.uniform(-1, 1), random.uniform(-1, 1), random.uniform(0.2, 1.2)).normalized()
            s_vel = rand_dir * random.uniform(12.0, 26.0)
            self.vfx.spawn_spark(blast_pos, s_vel, life=random.uniform(0.3, 0.6))

        # Radial impulse on props
        for prop in list(self.props):
            if prop == source_obj or getattr(prop, "has_exploded", False):
                continue
            if hasattr(prop, "np") and prop.np.isEmpty():
                continue
            prop_pos = prop.get_pos()
            impulse, ratio, is_in = calculate_radial_explosion_impulse(blast_pos, prop_pos, max_force, radius, upward_lift=7.0)
            if not is_in:
                continue
            if getattr(prop, "is_held", False):
                # Held barrels still cook; don't yeet them out of the hands with impulse
                if hasattr(prop, "take_damage"):
                    prop.take_damage(40.0 * ratio, blast_pos)
                continue
            prop.apply_impulse(impulse, blast_pos)
            if hasattr(prop, "take_damage"):
                prop.take_damage(40.0 * ratio, blast_pos)

        # Purge exploded props immediately so subsequent detonations in the same frame don't encounter them
        self.props = [p for p in self.props if not getattr(p, "has_exploded", False)]
        self._props_dirty = True
        self._rebuild_prop_lookup()

        # Radial impulse and balance decay on puppet character
        puppet_pos = self.puppet.get_torso_pos()
        p_impulse, p_ratio, p_is_in = calculate_radial_explosion_impulse(blast_pos, puppet_pos, max_force * 0.9, radius, upward_lift=6.0)
        if p_is_in:
            self.puppet.take_blast_impact(p_impulse, p_ratio)

    def _spawn_grenade(self, spawn_pos, throw_vel):
        while len(self.grenades) >= MAX_ACTIVE_GRENADES:
            oldest = self.grenades.pop(0)
            if hasattr(oldest, "destroy"):
                oldest.destroy()
        grenade = ThrowableFragGrenade(
            self.bullet, self.render, self.loader, spawn_pos, throw_vel,
            sfx_callback=self.play_sfx,
            explode_callback=self.trigger_explosion
        )
        self.grenades.append(grenade)

    def _do_throw_grenade(self):
        if self.paused:
            return
        self.puppet.trigger_grenade_throw(self.current_3d_target)

    def _make_ground(self):
        shape = BulletPlaneShape(Vec3(0, 0, 1), 0)
        node  = BulletRigidBodyNode("ground")
        node.setFriction(0.5)
        node.addShape(shape)
        node.setIntoCollideMask(BitMask32.bit(COLLISION_GROUP_GROUND))
        self.render.attachNewNode(node).setPos(0, 0, 0)
        self.bullet.attachRigidBody(node)
        self.ground_node = node

        cm = CardMaker("arena")
        cm.setFrame(-60, 60, -60, 60)
        self.gv = self.render.attachNewNode(cm.generate())
        self.gv.setP(-90)
        self.gv.setPos(0, 0, 0.001)
        self.gv.setColor(0.20, 0.46, 0.22, 1)

        ls = LineSegs()
        ls.setColor(0.16, 0.38, 0.18, 1)
        ls.setThickness(1)
        for i in range(-30, 31, 2):
            ls.moveTo(i, -60, 0.003); ls.drawTo(i, 60, 0.003)
            ls.moveTo(-60, i, 0.003); ls.drawTo(60, i, 0.003)
        self.render.attachNewNode(ls.create())



    def _make_lights(self):
        d = DirectionalLight("sun")
        d.setColor(Vec4(1.0, 0.96, 0.88, 1))
        dn = self.render.attachNewNode(d)
        dn.setHpr(45, -50, 0)
        self.render.setLight(dn)

        a = AmbientLight("fill")
        a.setColor(Vec4(0.38, 0.40, 0.48, 1))
        self.render.setLight(self.render.attachNewNode(a))

        self.flash_light = DynamicFlashLight(self.render)

    def _rebuild_prop_lookup(self):
        """Rebuild the node-to-prop dictionary for O(1) hit detection."""
        if not getattr(self, "_props_dirty", True):
            return
        self._node_to_prop = {}
        for p in self.props:
            if hasattr(p, 'node') and p.node:
                self._node_to_prop[p.node] = p
        self._props_dirty = False

    def _spawn_props(self):
        crate_pos = [
            (2.5,  2.0, 0.3), (2.5,  2.0, 0.9), (3.1,  2.0, 0.3),
            (-3.0, 2.5, 0.3), (-3.0, 3.1, 0.3), (-3.0, 2.5, 0.9),
            (0.0,  5.0, 0.3), (0.6,  5.0, 0.3), (0.3,  5.0, 0.9),
            (-2.5,-3.0, 0.3), ( 2.5,-3.0, 0.3), ( 0.0,-4.0, 0.3),
        ]
        for pos in crate_pos:
            self.props.append(InteractiveCrate(self.bullet, self.render, self.loader, pos))

        pin_pos = [
            (0.0, 2.5, 0.3),
            (-0.25, 2.9, 0.3), (0.25, 2.9, 0.3),
            (-0.50, 3.3, 0.3), (0.0, 3.3, 0.3), (0.50, 3.3, 0.3)
        ]
        for pos in pin_pos:
            self.props.append(BowlingPin(self.bullet, self.render, self.loader, pos))

        self.props.append(GunWeapon(self.bullet, self.render, self.loader, (-1.5, 0.8, 0.2), "pistol"))
        self.props.append(GunWeapon(self.bullet, self.render, self.loader, (0.0, 1.2, 0.2), "rifle"))
        self.props.append(GunWeapon(self.bullet, self.render, self.loader, (1.5, 0.8, 0.2), "shotgun"))

        self.props.append(GunWeapon(self.bullet, self.render, self.loader, (-2.5, 4.0, 0.2), "rifle"))
        self.props.append(GunWeapon(self.bullet, self.render, self.loader, ( 2.5, 4.0, 0.2), "shotgun"))

        # Hazardous Explosive Fuel Barrels (A3P inspired)
        barrel_positions = [
            ( 1.8,  3.6, 0.38),
            (-2.2,  3.8, 0.38),
            ( 4.2, -1.8, 0.38),
            (-3.8, -2.2, 0.38),
        ]
        for b_pos in barrel_positions:
            barrel = ExplosiveBarrel(self.bullet, self.render, self.loader, b_pos)
            barrel.set_callbacks(self.trigger_explosion, self.play_sfx)
            self.props.append(barrel)

        for g_pos in ((-4.2, 1.2, 0.2), (4.2, 1.2, 0.2), (0.0, -5.5, 0.2)):
            self.props.append(GrenadePickup(self.bullet, self.render, self.loader, g_pos, GRENADE_PICKUP_COUNT))
        self._props_dirty = True

    def _bind_actions(self):
        for pk in ("mouse1", "f", "F", "j", "J"): self.accept(pk, self._do_primary_click)
        for ek in ("mouse3", "e", "E"): self.accept(ek, self._do_pickup)
        for rk in ("r", "R"): self.accept(rk, lambda: (self.paused or self.puppet.trigger_reload()))
        for gk in ("g", "G"): self.accept(gk, self._do_throw_grenade)

        # Mouse Scroll & +/- Weapon Switching
        self.accept("wheel_up",   lambda: (self.paused or self.puppet.cycle_weapon(1)))
        self.accept("wheel_down", lambda: (self.paused or self.puppet.cycle_weapon(-1)))
        self.accept("+",          lambda: (self.paused or self.puppet.cycle_weapon(1)))
        self.accept("=",          lambda: (self.paused or self.puppet.cycle_weapon(1)))
        self.accept("-",          lambda: (self.paused or self.puppet.cycle_weapon(-1)))
        self.accept("_",          lambda: (self.paused or self.puppet.cycle_weapon(-1)))

        # Direct Weapon Keys
        self.accept("1", lambda: (self.paused or self.puppet.switch_weapon_slot(1)))
        self.accept("2", lambda: (self.paused or self.puppet.switch_weapon_slot(2)))
        self.accept("3", lambda: (self.paused or self.puppet.switch_weapon_slot(3)))

        # V Key: 3-Stage Camera Zoom Toggle
        for vk in ("v", "V"): self.accept(vk, self._cycle_camera_zoom)

        for hk in ("h", "H"): self.accept(hk, self._toggle_ice)
        for qk in ("q", "Q"): self.accept(qk, lambda: (self.paused or self.puppet.drop_active_weapon()))
        for pk in ("p", "P"): self.accept(pk, self._toggle_pause)

        self.accept("tab", lambda: self._set_mouse_lock(not self.mouse_locked))
        self.accept("escape", self._shutdown)

    def _toggle_pause(self):
        self.paused = not self.paused
        if self.paused:
            self.pause_text.show()
        else:
            self.pause_text.hide()

    def _init_gamepad(self):
        self._gamepad = None
        try:
            from panda3d.core import InputDevice
            mgr = getattr(self, "devices", None)
            if mgr is None:
                return
            pads = mgr.getDevices(InputDevice.DeviceClass.gamepad)
            if pads:
                self._gamepad = pads[0]
                try:
                    self.attachInputDevice(self._gamepad, prefix="gamepad")
                except Exception:
                    pass
        except Exception:
            self._gamepad = None

    def _poll_gamepad(self):
        """Returns (mx, my, jump, sprint, shoot_held) extras from the first gamepad, or zeros."""
        mx = my = 0.0
        jump = sprint = shoot = False
        pad = self._gamepad
        if pad is None:
            return mx, my, jump, sprint, shoot
        try:
            from panda3d.core import InputDevice
            lx = pad.findAxis(InputDevice.Axis.left_x).value
            ly = pad.findAxis(InputDevice.Axis.left_y).value
            dead = 0.22
            if abs(lx) > dead: mx = max(-1.0, min(1.0, lx))
            if abs(ly) > dead: my = max(-1.0, min(1.0, ly))
            # Panda3D left stick Y is often inverted vs WASD
            my = -my
            rx = pad.findAxis(InputDevice.Axis.right_x).value
            ry = pad.findAxis(InputDevice.Axis.right_y).value
            if abs(rx) > dead or abs(ry) > dead:
                self.cam_yaw -= rx * CAM_SENSITIVITY * 14.0
                self.cam_pitch = max(-55.0, min(80.0, self.cam_pitch + ry * CAM_SENSITIVITY * 14.0))
            jump = bool(pad.findButton("face_a").pressed)
            sprint = bool(pad.findButton("lshoulder").pressed or pad.findButton("lstick").pressed)
            trigger = pad.findAxis(InputDevice.Axis.right_trigger).value
            shoot = trigger > 0.4 or bool(pad.findButton("rshoulder").pressed)
        except Exception:
            return 0.0, 0.0, False, False, False
        return mx, my, jump, sprint, shoot

    def _shutdown(self):
        """Clean shutdown: remove physics bodies and close window."""
        try:
            self.taskMgr.remove("update")
        except Exception:
            pass
        if hasattr(self, 'puppet') and self.puppet:
            self.puppet.destroy()
        for p in list(getattr(self, "props", [])):
            if hasattr(p, 'destroy'):
                p.destroy()
        for c in list(getattr(self, "casings", [])):
            if hasattr(c, 'destroy'):
                c.destroy()
        for g in list(getattr(self, "grenades", [])):
            if hasattr(g, 'destroy'):
                g.destroy()
        if hasattr(self, "vfx") and hasattr(self.vfx, "destroy"):
            self.vfx.destroy()
        self.userExit()

    def _do_primary_click(self):
        if self.paused:
            return
        self.puppet.trigger_primary_action(self.props, self.current_3d_target)

    def _do_pickup(self):
        if self.paused:
            return
        self.puppet.trigger_pickup(self.props)
        self._props_dirty = True

    def _toggle_ice(self):
        if self.paused:
            return
        is_ice = self.puppet.toggle_ice_mode()
        self.ground_node.setFriction(0.04 if is_ice else 0.50)
        if is_ice:
            self.gv.setColor(0.35, 0.65, 0.85, 1)
        else:
            self.gv.setColor(0.20, 0.46, 0.22, 1)

    def _letter_down(self, is_btn, ch):
        return is_btn(KeyboardButton.asciiKey(ch.lower())) or is_btn(KeyboardButton.asciiKey(ch.upper()))

    def _set_hud_text(self, node, value, cache_attr):
        if getattr(self, cache_attr, None) != value:
            node.setText(value)
            setattr(self, cache_attr, value)

    def _update(self, task):
        if getattr(self, "paused", False):
            return task.cont

        raw_dt = min(globalClock.getDt(), PHYSICS_MAX_DT)
        dt = self.hit_stop.process_dt(raw_dt)

        # ── UNRESTRICTED FULL 360° MOUSE LOOK ──
        if self.mouse_locked and getattr(self, "mouseWatcherNode", None) and self.mouseWatcherNode.hasMouse():
            if not self.win or not self.win.getProperties().getOpen():
                return task.cont
            md = self.win.getPointer(0)
            cx = self.win.getXSize() // 2
            cy = self.win.getYSize() // 2
            if cx <= 0 or cy <= 0:
                return task.cont
            dx = md.getX() - cx
            dy = md.getY() - cy

            if dx != 0 or dy != 0:
                self.cam_yaw   -= dx * CAM_SENSITIVITY
                self.cam_pitch  = max(-55.0, min(80.0, self.cam_pitch + dy * CAM_SENSITIVITY))
                self.win.movePointer(0, cx, cy)

        # ── SMOOTH CAMERA DISTANCE TRANSITION (V Key Preset Zoom) ──
        self.cam_dist += (self.cam_target_dist - self.cam_dist) * min(1.0, dt * 10.0)

        # ── DYNAMIC OVER-THE-SHOULDER CAMERA TRANSITION ──
        target_shoulder = 0.55 if self.puppet.is_holding_gun() else 0.0
        self.shoulder_x += (target_shoulder - self.shoulder_x) * min(1.0, dt * 10.0)

        # ── EXACT 2ND-ORDER CRITICALLY DAMPED CAMERA PIVOT TRACKING ──
        torso_pos = self.puppet.get_torso_pos()
        target_pos = torso_pos + Vec3(0, 0, 0.45)
        smoothed_pos = self.cam_pos_spring.update(target_pos, dt)
        self.cam_pivot.setPos(smoothed_pos)

        # Kinetic Trauma Screen Shake
        shake = self.trauma_system.update(dt)
        self.cam_pivot.setH(self.cam_yaw + shake.x)
        self.cam_pitch_pivot.setP(self.cam_pitch + shake.y)
        self.cam_pitch_pivot.setR(shake.z)

        # ── CAMERA OBSTACLE RAYCAST ANTI-CLIPPING ──
        ideal_cam_world = self.render.getRelativePoint(self.cam_pitch_pivot, Point3(self.shoulder_x, -self.cam_dist, 0.20))
        p_from = Point3(target_pos)
        p_to   = Point3(ideal_cam_world)
        cam_occ_ray = self.bullet.rayTestClosest(p_from, p_to, BitMask32(RAY_MASK_CAMERA))
        if cam_occ_ray.hasHit() and cam_occ_ray.getNode() != self.puppet.physics_body:
            occ_dist = (cam_occ_ray.getHitPos() - p_from).length()
            actual_dist = max(1.0, min(self.cam_dist, occ_dist - CAM_COLLISION_MARGIN))
        else:
            actual_dist = self.cam_dist

        if self.camera:
            self.camera.setPos(self.shoulder_x, -actual_dist, 0.20)

        # ── VELOCITY-COUPLED DYNAMIC FOV WARP ──
        char_v = self.puppet.physics_body.getLinearVelocity()
        cur_planar_speed = math.hypot(char_v.x, char_v.y)
        sprint_ratio = max(0.0, min(1.0, (cur_planar_speed - MOVE_SPEED) / max(0.1, SPRINT_SPEED - MOVE_SPEED)))
        target_fov = CAM_FOV_BASE + (CAM_FOV_SPRINT - CAM_FOV_BASE) * (sprint_ratio ** 1.8)
        cur_fov = self.cam_fov_spring.update(target_fov, dt)
        if getattr(self, "camLens", None):
            self.camLens.setFov(cur_fov)

        # ── TWO-RAY PINPOINT CROSSHAIR RAYCAST ──
        if self.camera:
            cam_world_pos  = self.camera.getPos(self.render)
            cam_world_quat = self.camera.getQuat(self.render)
            cam_fwd = cam_world_quat.getForward()

            p_from = Point3(cam_world_pos)
            p_to   = Point3(cam_world_pos + cam_fwd * 100.0)

            cam_ray = self.bullet.rayTestClosest(p_from, p_to, BitMask32(RAY_MASK_AIM))
            if cam_ray.hasHit() and cam_ray.getNode() != self.puppet.physics_body:
                self.current_3d_target = cam_ray.getHitPos()
            else:
                self.current_3d_target = p_to
        else:
            self.current_3d_target = Point3(0, 10, 1)

        # ── DIRECT HARDWARE POLLING (Continuous Shooting & Movement) ──
        is_btn = self.mouseWatcherNode.isButtonDown if getattr(self, "mouseWatcherNode", None) else lambda k: False
        w_down = self._letter_down(is_btn, 'w') or is_btn(KeyboardButton.up())
        s_down = self._letter_down(is_btn, 's') or is_btn(KeyboardButton.down())
        a_down = self._letter_down(is_btn, 'a') or is_btn(KeyboardButton.left())
        d_down = self._letter_down(is_btn, 'd') or is_btn(KeyboardButton.right())
        shift_down = (is_btn(KeyboardButton.shift()) or
                      is_btn(KeyboardButton.lshift()) or
                      is_btn(KeyboardButton.rshift()))
        space_down = is_btn(KeyboardButton.space())
        lmb_held   = is_btn(MouseButton.one()) or self._letter_down(is_btn, 'f')

        gp_mx, gp_my, gp_jump, gp_sprint, gp_shoot = self._poll_gamepad()
        space_down = space_down or gp_jump
        shift_down = shift_down or gp_sprint
        lmb_held = lmb_held or gp_shoot

        yr = math.radians(self.cam_yaw)
        fwd_x = -math.sin(yr); fwd_y =  math.cos(yr)
        rgt_x =  math.cos(yr); rgt_y =  math.sin(yr)

        raw_x = (1.0 if d_down else 0.0) - (1.0 if a_down else 0.0) + gp_mx
        raw_y = (1.0 if w_down else 0.0) - (1.0 if s_down else 0.0) + gp_my
        raw_x = max(-1.0, min(1.0, raw_x))
        raw_y = max(-1.0, min(1.0, raw_y))

        norm_x, norm_y = box_normalize_to_circle(raw_x, raw_y)

        world_mx = rgt_x * norm_x + fwd_x * norm_y
        world_my = rgt_y * norm_x + fwd_y * norm_y

        self.puppet.apply_movement(world_mx, world_my, space_down, shift_down, lmb_held, dt, self.cam_yaw, self.current_3d_target, self.props)
        if self.puppet.just_respawned:
            tp = self.puppet.get_torso_pos()
            self.cam_pos_spring.reset((tp.x, tp.y, tp.z + 0.45))
            self.cam_pivot.setPos(tp + Vec3(0, 0, 0.45))

        # ── CONTEXTUAL PROXIMITY PROMPTS ──
        puppet_pos = self.puppet.get_torso_pos()
        nearest_prop = None
        min_dist = 1.65

        for prop in self.props:
            if getattr(prop, "is_held", False):
                continue
            d = (prop.get_pos() - puppet_pos).length()
            if d < min_dist:
                min_dist = d
                nearest_prop = prop

        prompt = ""
        if nearest_prop:
            if getattr(nearest_prop, "is_gun", False):
                g_type = nearest_prop.weapon_type
                if g_type in self.puppet.weapons_inventory:
                    prompt = f"[E / RMB] Take Ammo (+{nearest_prop.cfg['ammo_pickup']} Rounds)"
                else:
                    prompt = f"[E / RMB] Pick Up {nearest_prop.name}"
            elif getattr(nearest_prop, "is_grenade_pickup", False):
                prompt = f"[E / RMB] Take {nearest_prop.name} (+{nearest_prop.grenade_amount})"
            else:
                prompt = f"[E / RMB] Pick Up {nearest_prop.name}"
        self._set_hud_text(self.prompt_text, prompt, "_prev_prompt_text")

        # ── WEAPON & AMMO HUD UPDATE ──
        grenade_tag = f"  |  FRAG: {self.puppet.grenades_count}/{MAX_GRENADES} [G]"
        if self.puppet.is_holding_gun():
            self.crosshair.show()
            gun = self.puppet.get_active_gun()
            if self.puppet.is_reloading:
                ammo_text = f"[{gun.name.upper()}]  |  [RELOADING...]{grenade_tag}"
            else:
                ammo_text = f"[{gun.name.upper()}]  |  AMMO: {gun.ammo_mag} / {gun.ammo_reserve}{grenade_tag}"
        elif self.puppet.held_prop:
            self.crosshair.hide()
            ammo_text = f"[HOLDING {self.puppet.held_prop.name.upper()}]{grenade_tag}"
        else:
            self.crosshair.hide()
            ammo_text = f"[UNARMED] (PUNCH / THROW){grenade_tag}"
        self._set_hud_text(self.hud_ammo, ammo_text, "_prev_hud_text")

        hp = int(round(self.puppet.health))
        hp_col = (0.55, 1.0, 0.55, 0.95) if hp > 40 else ((1.0, 0.75, 0.25, 0.95) if hp > 15 else (1.0, 0.35, 0.30, 0.95))
        hp_text = f"HP {hp}"
        if hp_text != getattr(self, "_prev_hp_text", ""):
            self.hud_hp.setText(hp_text)
            self.hud_hp.setFg(Vec4(*hp_col))
            self._prev_hp_text = hp_text

        # Update VFX via unified zero-allocation pool
        self.vfx.update(dt)

        # Update Throwable Frag Grenades
        self.grenades = [g for g in self.grenades if g.update(dt)]

        # Update Dynamic Flash Light
        if hasattr(self, "flash_light"):
            self.flash_light.update(dt)

        # Update Physical Spent Shell Casings
        self.casings = deque(c for c in self.casings if c.update(dt))

        # Update Prop Aerodynamics & Clean Destroyed Props
        for p in self.props:
            if hasattr(p, "update_physics"):
                p.update_physics(dt)
            pos = p.get_pos()
            if pos.z < KILL_FLOOR_Z or abs(pos.x) > ARENA_ESCAPE_LIMIT or abs(pos.y) > ARENA_ESCAPE_LIMIT:
                if hasattr(p, 'destroy'):
                    p.destroy()
                p.has_exploded = True
                self._props_dirty = True

        alive_props = [p for p in self.props if not getattr(p, "has_exploded", False)]
        if len(alive_props) != len(self.props):
            self._props_dirty = True
        self.props = alive_props
        self._rebuild_prop_lookup()

        # Respawn character if fallen off world or tunneled past the arena
        t_now = self.puppet.get_torso_pos()
        if t_now.z < KILL_FLOOR_Z or abs(t_now.x) > ARENA_ESCAPE_LIMIT or abs(t_now.y) > ARENA_ESCAPE_LIMIT:
            self.puppet.respawn_at(Vec3(0, 0, 0))
            self.cam_pos_spring.reset((0.0, 0.0, 3.0))

        # Step Bullet physics with deterministic substeps
        if dt > 0.0001:
            self.bullet.doPhysics(dt, PHYSICS_SUBSTEPS, PHYSICS_FIXED_DT)

        # Update Drop Shadow onto whatever is under the puppet
        t_pos = self.puppet.get_torso_pos()
        shadow_z = 0.004
        sh_from = Point3(t_pos.x, t_pos.y, t_pos.z + 0.2)
        sh_to = Point3(t_pos.x, t_pos.y, -2.0)
        sh_ray = self.bullet.rayTestClosest(sh_from, sh_to, BitMask32(RAY_MASK_GROUND))
        if sh_ray.hasHit() and sh_ray.getNode() != self.puppet.physics_body:
            shadow_z = sh_ray.getHitPos().z + 0.004
        self.shadow_np.setPos(t_pos.x, t_pos.y, shadow_z)
        h_factor = max(0.1, 1.0 - (max(0.0, t_pos.z - shadow_z) * 0.25))
        self.shadow_np.setScale(h_factor)
        self.shadow_np.setColor(0.08, 0.16, 0.08, 0.6 * h_factor)

        return task.cont


if __name__ == "__main__":
    PuppetEngine().run()
