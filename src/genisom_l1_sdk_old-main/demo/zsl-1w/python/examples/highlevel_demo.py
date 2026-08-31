#import os
#import platform
#import sys
#arch = platform.machine().replace('amd64', 'x86_64').replace('arm64', 'aarch64')
#lib_path = os.path.abspath(f'{os.path.dirname(__file__)}/../../../../lib/zsl-1w/{arch}')
#
#sys.path.insert(0, lib_path)
#import mc_sdk_zsl_1w_py
#import time
#
#app=mc_sdk_zsl_1w_py.HighLevel()
#app.initRobot("192.168.234.234",43988, "192.168.234.1") #local_ip, local_port, dog_ip
#app.standUp()
#time.sleep(2)
##app.move(0.2, 0, 0)
#app.attitudeControl(0,0,-0.2,0)
#time.sleep(10)
#app.attitudeControl(0,0,0.2,0)
#time.sleep(10)
#app.standUp()
#time.sleep(4)
#while True:  
#    time.sleep(2)
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import platform
import sys
import time
import threading

arch = platform.machine().replace('amd64', 'x86_64').replace('arm64', 'aarch64')
lib_path = os.path.abspath(f'{os.path.dirname(__file__)}/../../../../lib/zsl-1w/{arch}')
sys.path.insert(0, lib_path)

import mc_sdk_zsl_1w_py

# Global flag to stop threads
running = True

def move_loop(app, vx, vy, wz, freq=20):
    """Continuously send move command at specified frequency"""
    period = 1.0 / freq
    while running:
        try:
            app.move(vx, vy, wz)
        except Exception as e:
            print(f"Move error: {e}")
        time.sleep(period)

def attitude_loop(app, start_yaw, end_yaw, duration, freq=10):
    """Gradually change yaw from start to end over duration"""
    steps = int(duration * freq)
    if steps == 0:
        steps = 1
    step_size = (end_yaw - start_yaw) / steps
    current_yaw = start_yaw
    period = 1.0 / freq
    for _ in range(steps):
        if not running:
            break
        try:
            app.attitudeControl(0.0, 0.0, current_yaw, 0.0)
        except Exception as e:
            print(f"Attitude error: {e}")
        current_yaw += step_size
        time.sleep(period)
    # Final set to end_yaw
    app.attitudeControl(0.0, 0.0, end_yaw, 0.0)

if __name__ == "__main__":
    app = mc_sdk_zsl_1w_py.HighLevel()
    app.initRobot("192.168.234.234", 43988, "192.168.234.1")
    app.standUp()
    time.sleep(3)

    # Start move thread (e.g., forward at 0.5 m/s, no rotation)
    move_thread = threading.Thread(target=move_loop, args=(app, 0.5, 0.0, 0.0, 20))
    move_thread.daemon = True
    move_thread.start()

    # Now change yaw dynamically while moving
    print("Moving forward and turning left...")
    attitude_loop(app, 0.0, -0.6, 4.0, 10)   # 4 seconds from 0 to -0.6 rad

    print("Moving forward and turning right...")
    attitude_loop(app, -0.6, 0.6, 6.0, 10)   # 6 seconds from -0.6 to +0.6 rad

    # Stop everything
    running = False
    move_thread.join(timeout=1)
    app.move(0.0, 0.0, 0.0)
    app.standUp()
    print("Done.")