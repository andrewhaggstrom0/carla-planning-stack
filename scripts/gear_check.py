"""Ego drivetrain check: print the gearbox config, then hold throttle 0.6 from rest on a straight
and log speed + gear every tick (sync mode, 20 Hz) to see whether shifts cause speed flatlines."""
import carla

client = carla.Client("localhost", 2000); client.set_timeout(10.0)
world = client.get_world()
orig = world.get_settings()
st = world.get_settings(); st.synchronous_mode, st.fixed_delta_seconds = True, 0.05
world.apply_settings(st)
bp = world.get_blueprint_library().find("vehicle.tesla.model3")
car = None
try:
    for sp in world.get_map().get_spawn_points():
        car = world.try_spawn_actor(bp, sp)
        if car:
            break
    world.tick()
    pc = car.get_physics_control()
    print(f"gear_switch_time {pc.gear_switch_time:.2f} s | use_gear_autobox {pc.use_gear_autobox} | "
          f"final_ratio {pc.final_ratio:.2f} | forward gears {len(pc.forward_gears)}")
    for i, g in enumerate(pc.forward_gears):
        print(f"   gear {i + 1}: ratio {g.ratio:.2f}  up {g.up_ratio:.2f}  down {g.down_ratio:.2f}")
    print("\n   t     v   gear  dv/tick")
    v_prev, gear_prev = 0.0, None
    for k in range(200):                            # 10 s
        car.apply_control(carla.VehicleControl(throttle=0.6))
        world.tick()
        vel = car.get_velocity(); v = (vel.x ** 2 + vel.y ** 2) ** 0.5
        gear = car.get_control().gear
        if gear != gear_prev or k % 10 == 0:
            print(f"{0.05 * (k + 1):5.2f} {v:5.2f}   {gear:3d}  {v - v_prev:+.3f}" + ("   <- shift" if gear_prev is not None and gear != gear_prev else ""))
        v_prev, gear_prev = v, gear
finally:
    if car:
        car.destroy()
    world.apply_settings(orig)
    world.tick() if orig.synchronous_mode else None
