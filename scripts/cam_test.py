"""Does an RGB camera deliver frames on this CARLA setup? Town03, sync mode, small then full size; stops at the
first failure (a struggling GPU should not be pushed further). Always restores async mode."""
import queue
import sys
import time

import carla

c = carla.Client("localhost", 2000)
c.set_timeout(60.0)
w = c.get_world()
if not w.get_map().name.endswith("Town03"):
    print("loading Town03 ...", flush=True)
    w = c.load_world("Town03")
c.set_timeout(10.0)
print("map:", w.get_map().name, flush=True)
bp_lib = w.get_blueprint_library()
car = w.try_spawn_actor(bp_lib.find("vehicle.lincoln.mkz_2017"), w.get_map().get_spawn_points()[0])
if car is None:
    sys.exit("could not spawn the test car")


def trial(name, wh, n=40):
    s = w.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
    w.apply_settings(s)
    bp = bp_lib.find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(wh[0])); bp.set_attribute("image_size_y", str(wh[1]))
    cam = w.spawn_actor(bp, carla.Transform(carla.Location(x=-7.5, z=3.4), carla.Rotation(pitch=-15)), attach_to=car)
    q = queue.Queue()
    cam.listen(q.put)
    got, t0 = 0, time.time()
    try:
        for k in range(n):
            w.tick(5.0)
            q.get(timeout=5.0)
            got += 1
    except (RuntimeError, queue.Empty) as e:
        print(f"  {name}: stopped after {got} frames ({type(e).__name__}: {str(e)[:80]})", flush=True)
    finally:
        try:
            cam.stop(); cam.destroy()
        except RuntimeError:
            pass
    print(f"{name}: {got}/{n} frames in {time.time() - t0:.1f} s", flush=True)
    return got == n


try:
    if trial("sync 640x360 ", (640, 360)):
        trial("sync 1280x720", (1280, 720))
finally:
    try:
        car.destroy()
        s = w.get_settings(); s.synchronous_mode, s.fixed_delta_seconds = False, None; w.apply_settings(s)
        print("world restored to async", flush=True)
    except RuntimeError as e:
        print("cleanup failed (server not answering):", e)
