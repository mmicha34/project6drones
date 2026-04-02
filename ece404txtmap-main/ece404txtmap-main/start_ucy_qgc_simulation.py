from __future__ import annotations

import shutil
import subprocess

DRONE_CONFIGS = (
    {
        "name": "drone1",
        "instance": 0,
        "sysid": 1,
        "python_port": 14550,
        "map_port": 14551,
        "qgc_port": 14555,
        "location": "35.145300,33.410900,50,0",
    },
    {
        "name": "drone2",
        "instance": 1,
        "sysid": 2,
        "python_port": 14560,
        "map_port": 14561,
        "qgc_port": 14556,
        "location": "35.145360,33.410980,50,0",
    },
)


def start_simulator(drone: dict[str, object]) -> None:
    powershell_exe = shutil.which("powershell.exe") or shutil.which("powershell")
    if powershell_exe is None:
        raise RuntimeError("Could not find PowerShell from WSL. Expected powershell.exe to be available.")

    sim_command = (
        "cd ~/ardupilot/ArduCopter && "
        "sim_vehicle.py "
        f"-v ArduCopter -I{drone['instance']} -w "
        f"--sysid {drone['sysid']} "
        f"--out udp:127.0.0.1:{drone['python_port']} "
        f"--out udp:127.0.0.1:{drone['map_port']} "
        f"--out udp:127.0.0.1:{drone['qgc_port']} "
        "--no-rebuild --console "
        f"--custom-location={drone['location']}"
    )

    subprocess.Popen(
        [
            powershell_exe,
            "-NoProfile",
            "-Command",
            (
                "Start-Process powershell.exe "
                f"-ArgumentList '-NoExit', '-Command', 'wsl -d Ubuntu bash -lc \"{sim_command}\"'"
            ),
        ]
    )


def main() -> None:
    print("Starting University of Cyprus simulation...")
    print("drone1 will use Python UDP 14550, map UDP 14551, and QGroundControl UDP 14555")
    print("drone2 will use Python UDP 14560, map UDP 14561, and QGroundControl UDP 14556")

    for drone in DRONE_CONFIGS:
        print(f"Launching {drone['name']}...")
        start_simulator(drone)

    print("\nOpen QGroundControl and make sure it listens on UDP 14555 and 14556.")
    print("Then run:")
    print("python3 live_dual_drone_map.py --drone1-port 14551 --drone2-port 14561")
    print("python3 person_detection_scenarios.py --buildings-file building_locations.txt --seed 7 --scan-delay 2 --altitude 10")


if __name__ == "__main__":
    main()
