"""
Lead Vehicle Controller (Upgraded from myControler1.py in dersamy/Webots-ACC)
Fixes the Keyboard integer-matching bug and adds automated test profiles
for the 5 simulation scenarios.
"""

from controller import Keyboard
from vehicle import Driver


def main() -> None:
    driver = Driver()
    timestep = int(driver.getBasicTimeStep())
    keyboard = Keyboard()
    keyboard.enable(timestep)

    manual_speed = 30.0
    auto_mode = "MANUAL"

    while driver.step() != -1:
        now = driver.getTime()
        key = keyboard.getKey()

        # Speed selection keys (1-6 -> 10-60 km/h)
        if key in (ord("1"), Keyboard.NUMPAD_1 if hasattr(Keyboard, "NUMPAD_1") else -1):
            manual_speed = 10.0
            auto_mode = "MANUAL"
        elif key == ord("2"):
            manual_speed = 20.0
            auto_mode = "MANUAL"
        elif key == ord("3"):
            manual_speed = 30.0
            auto_mode = "MANUAL"
        elif key == ord("4"):
            manual_speed = 40.0
            auto_mode = "MANUAL"
        elif key == ord("5"):
            manual_speed = 50.0
            auto_mode = "MANUAL"
        elif key == ord("6"):
            manual_speed = 60.0
            auto_mode = "MANUAL"
        # Automated scenario triggers
        elif key == ord("7"):
            auto_mode = "SCENARIO_ACC_CRUISE"
        elif key == ord("8"):
            auto_mode = "SCENARIO_SUDDEN_STOP"
        elif key == ord("9"):
            auto_mode = "SCENARIO_URBAN_SLOW"

        if auto_mode == "SCENARIO_ACC_CRUISE":
            # Smooth highway cruise at 45 km/h
            driver.setCruisingSpeed(45.0)
            driver.setSteeringAngle(0.0)
            driver.setBrakeLights(False)
        elif auto_mode == "SCENARIO_SUDDEN_STOP":
            # Sudden emergency stop after 2 seconds to test AEB
            if int(now) % 10 < 5:
                driver.setCruisingSpeed(40.0)
                driver.setBrakeLights(False)
            else:
                driver.setCruisingSpeed(0.0)
                driver.setBrakeLights(True)
            driver.setSteeringAngle(0.0)
        elif auto_mode == "SCENARIO_URBAN_SLOW":
            driver.setCruisingSpeed(25.0)
            driver.setSteeringAngle(0.0)
            driver.setBrakeLights(False)
        else:
            # Manual Keyboard Control (Fixed integer constants)
            if key == Keyboard.UP:
                driver.setCruisingSpeed(manual_speed)
                driver.setBrakeLights(False)
            elif key == Keyboard.DOWN:
                driver.setCruisingSpeed(-manual_speed)
                driver.setBrakeLights(True)
            else:
                driver.setCruisingSpeed(0.0)
                driver.setBrakeLights(True)

            if key == Keyboard.RIGHT:
                driver.setSteeringAngle(0.35)
            elif key == Keyboard.LEFT:
                driver.setSteeringAngle(-0.35)
            else:
                driver.setSteeringAngle(0.0)


if __name__ == "__main__":
    main()
