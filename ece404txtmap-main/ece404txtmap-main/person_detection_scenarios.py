from __future__ import annotations

import argparse
import json
import math
import random
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

from pymavlink import mavutil

DRONE_PORTS = {
    "drone1": "udp:127.0.0.1:14550",
    "drone2": "udp:127.0.0.1:14560",
    "drone3": "udp:127.0.0.1:14570",
    "drone4": "udp:127.0.0.1:14580",
    "drone5": "udp:127.0.0.1:14590",
    "drone6": "udp:127.0.0.1:14600",
}
PRIMARY_DRONES = ("drone1", "drone2", "drone3")
BACKUP_DRONES = ("drone4", "drone5", "drone6")

DEFAULT_ALTITUDE_M = 10.0
DEFAULT_HIGH_PROBABILITY = 1.0
DEFAULT_LOW_PROBABILITY = 0.0
WAYPOINT_REACH_THRESHOLD_M = 3.0
POSITION_TIMEOUT_S = 5.0
DEFAULT_EVENT_LOG = Path("mission_events.jsonl")
DEFAULT_BUILDINGS_FILE = Path("building_locations.txt")
EXPECTED_BUILDING_COUNT = 6


@dataclass(frozen=True)
class Position:
    lat: float
    lon: float
    alt: float


@dataclass(frozen=True)
class BuildingTarget:
    name: str
    lat: float
    lon: float
    altitude_m: float
    probability: float
    probability_label: str

    def position(self) -> Position:
        return Position(self.lat, self.lon, self.altitude_m)


@dataclass(frozen=True)
class DetectionAttempt:
    scout_name: str
    step: int
    building_name: str
    probability: float
    random_value: float
    detected: bool
    position: Position


@dataclass(frozen=True)
class BackupDispatchResult:
    backup_name: str
    building_name: str
    source_scout: str
    position: Position


class MissionEventLogger:
    def __init__(self, path: Path) -> None:
        self.path = path
        self._lock = threading.Lock()
        self.path.write_text("", encoding="utf-8")

    def log(self, event: str, message: str, **extra: object) -> None:
        payload = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "event": event,
            "message": message,
        }
        payload.update(extra)
        with self._lock:
            with self.path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(payload, ensure_ascii=False) + "\n")


class DroneConnection:
    def __init__(self, name: str, endpoint: str) -> None:
        self.name = name
        self.endpoint = endpoint
        self.link: Optional[mavutil.mavfile] = None

    def connect(self) -> None:
        if self.link is not None:
            return
        print(f"{self.name}: connecting on {self.endpoint} ...")
        link = mavutil.mavlink_connection(self.endpoint, source_system=250)
        heartbeat = link.wait_heartbeat(timeout=20)
        link.target_system = heartbeat.get_srcSystem()
        link.target_component = heartbeat.get_srcComponent()
        self.link = link
        print(
            f"{self.name}: connected with sysid={link.target_system} "
            f"compid={link.target_component}"
        )

    def require_link(self) -> mavutil.mavfile:
        if self.link is None:
            raise RuntimeError(f"{self.name}: drone is not connected")
        return self.link

    def wait_for_position(self, timeout_s: float = POSITION_TIMEOUT_S) -> Position:
        link = self.require_link()
        message = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout_s)
        if not message:
            raise RuntimeError(f"{self.name}: timed out waiting for GLOBAL_POSITION_INT")
        return Position(
            lat=message.lat / 1e7,
            lon=message.lon / 1e7,
            alt=message.relative_alt / 1000.0,
        )

    def set_guided(self) -> None:
        link = self.require_link()
        mapping = link.mode_mapping()
        if not mapping or "GUIDED" not in mapping:
            raise RuntimeError(f"{self.name}: GUIDED mode is not available")
        mode_id = mapping["GUIDED"]
        link.mav.set_mode_send(
            link.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        print(f"{self.name}: switching to GUIDED")
        time.sleep(1)

    def arm(self) -> None:
        link = self.require_link()
        print(f"{self.name}: arming")
        link.mav.command_long_send(
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        time.sleep(2)

    def takeoff(self, altitude_m: float) -> None:
        link = self.require_link()
        print(f"{self.name}: taking off to {altitude_m:.1f} m")
        link.mav.command_long_send(
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            altitude_m,
        )
        self.wait_until_altitude(altitude_m * 0.9)

    def wait_until_altitude(self, minimum_altitude_m: float, timeout_s: float = 45.0) -> None:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            position = self.wait_for_position()
            print(f"{self.name}: altitude={position.alt:.1f} m")
            if position.alt >= minimum_altitude_m:
                return
            time.sleep(1)
        raise RuntimeError(f"{self.name}: takeoff timed out")

    def goto(self, position: Position) -> None:
        link = self.require_link()
        print(
            f"{self.name}: going to lat={position.lat:.6f}, "
            f"lon={position.lon:.6f}, alt={position.alt:.1f} m"
        )
        link.mav.set_position_target_global_int_send(
            0,
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            int(0b110111111000),
            int(position.lat * 1e7),
            int(position.lon * 1e7),
            position.alt,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def wait_until_close(self, target: Position, threshold_m: float = WAYPOINT_REACH_THRESHOLD_M) -> Position:
        while True:
            current = self.wait_for_position()
            separation = distance_m(current, target)
            print(
                f"{self.name}: now at lat={current.lat:.6f}, lon={current.lon:.6f}, "
                f"alt={current.alt:.1f} m, dist={separation:.1f} m"
            )
            if separation <= threshold_m:
                return current
            time.sleep(1)


class BackupDispatcher:
    def __init__(
        self,
        drone: DroneConnection,
        altitude_m: float,
        event_logger: MissionEventLogger,
    ) -> None:
        self.drone = drone
        self.altitude_m = altitude_m
        self.event_logger = event_logger
        self.results: list[BackupDispatchResult] = []
        self._prepared = False
        self._current_target: Optional[BuildingTarget] = None
        self._condition = threading.Condition()
        self._pending_target: Optional[tuple[int, BuildingTarget, str]] = None
        self._latest_sequence = 0
        self._stop_requested = False
        self._thread = threading.Thread(target=self._run, name=f"{drone.name}-dispatcher", daemon=True)
        self._failure: Optional[BaseException] = None

    def start(self) -> None:
        self._thread.start()

    def dispatch(self, target: BuildingTarget, source_scout: str) -> None:
        with self._condition:
            self._latest_sequence += 1
            self._pending_target = (self._latest_sequence, target, source_scout)
            self._condition.notify_all()

    def is_idle(self) -> bool:
        with self._condition:
            return self._current_target is None and self._pending_target is None

    def current_target_name(self) -> Optional[str]:
        with self._condition:
            if self._pending_target is not None:
                return self._pending_target[1].name
            if self._current_target is not None:
                return self._current_target.name
            return None

    def finish(self) -> None:
        with self._condition:
            self._stop_requested = True
            self._condition.notify_all()

    def wait(self) -> None:
        self._thread.join()
        if self._failure is not None:
            raise RuntimeError(f"{self.drone.name}: backup dispatcher failed") from self._failure

    def _ensure_prepared(self) -> None:
        if self._prepared:
            return
        prepare_for_mission(self.drone, self.altitude_m, self.event_logger)
        self._prepared = True

    def _run(self) -> None:
        current_sequence = 0
        try:
            while True:
                with self._condition:
                    while (
                        (self._pending_target is None or self._pending_target[0] == current_sequence)
                        and not self._stop_requested
                    ):
                        self._condition.wait()

                    if self._stop_requested and (
                        self._pending_target is None or self._pending_target[0] == current_sequence
                    ):
                        return

                    sequence, target, source_scout = self._pending_target
                    self._pending_target = None
                    previous_target = self._current_target

                self._ensure_prepared()
                current_sequence = sequence
                self._current_target = target
                target_position = target.position()

                if previous_target is not None and previous_target.name != target.name:
                    self.event_logger.log(
                        "backup_retask",
                        f"{self.drone.name} leaving {previous_target.name} to support {target.name}",
                        drone=self.drone.name,
                        previous_location=previous_target.name,
                        location=target.name,
                        source_scout=source_scout,
                    )

                print(
                    f"\n{self.drone.name}: heading to {target.name} "
                    f"after detection by {source_scout}"
                )
                self.event_logger.log(
                    "response_launch",
                    f"{self.drone.name} heading to {target.name} after detection by {source_scout}",
                    drone=self.drone.name,
                    location=target.name,
                    source_scout=source_scout,
                    lat=target_position.lat,
                    lon=target_position.lon,
                    alt=target_position.alt,
                )
                self.drone.goto(target_position)

                while True:
                    current_position = self.drone.wait_for_position()
                    separation = distance_m(current_position, target_position)
                    with self._condition:
                        retasked = self._pending_target is not None and self._pending_target[0] != current_sequence
                    if retasked:
                        print(f"{self.drone.name}: retasked before arrival, redirecting")
                        break

                    print(
                        f"{self.drone.name}: en route to {target.name}, dist={separation:.1f} m"
                    )
                    if separation <= WAYPOINT_REACH_THRESHOLD_M:
                        print(f"{self.drone.name}: waiting at {target.name}")
                        self.results.append(
                            BackupDispatchResult(
                                backup_name=self.drone.name,
                                building_name=target.name,
                                source_scout=source_scout,
                                position=current_position,
                            )
                        )
                        self.event_logger.log(
                            "response_arrival",
                            f"{self.drone.name} reached {target.name} and is waiting",
                            drone=self.drone.name,
                            location=target.name,
                            source_scout=source_scout,
                            lat=current_position.lat,
                            lon=current_position.lon,
                            alt=current_position.alt,
                        )
                        break
                    time.sleep(1)
        except BaseException as exc:  # pragma: no cover - runtime defensive path
            self._failure = exc


class BackupCoordinator:
    def __init__(self, dispatchers: list[BackupDispatcher], event_logger: MissionEventLogger) -> None:
        self.dispatchers = dispatchers
        self.event_logger = event_logger
        self._lock = threading.Lock()

    def start(self) -> None:
        for dispatcher in self.dispatchers:
            dispatcher.start()

    def finish(self) -> None:
        for dispatcher in self.dispatchers:
            dispatcher.finish()

    def wait(self) -> None:
        for dispatcher in self.dispatchers:
            dispatcher.wait()

    def results(self) -> list[BackupDispatchResult]:
        return [result for dispatcher in self.dispatchers for result in dispatcher.results]

    def dispatch(self, target: BuildingTarget, source_scout: str) -> None:
        with self._lock:
            idle_dispatcher = next((dispatcher for dispatcher in self.dispatchers if dispatcher.is_idle()), None)
            if idle_dispatcher is not None:
                chosen = idle_dispatcher
                message = f"{chosen.drone.name} assigned to support {target.name}"
            else:
                chosen = self.dispatchers[0]
                message = (
                    f"All backup drones are busy, so {chosen.drone.name} is leaving "
                    f"{chosen.current_target_name() or 'its current post'} to support {target.name}"
                )

            self.event_logger.log(
                "response_assignment",
                message,
                drone=chosen.drone.name,
                location=target.name,
                source_scout=source_scout,
                lat=target.lat,
                lon=target.lon,
                alt=target.altitude_m,
            )
            chosen.dispatch(target, source_scout)


class ScoutWorker(threading.Thread):
    def __init__(
        self,
        drone: DroneConnection,
        targets: list[BuildingTarget],
        *,
        seed: Optional[int],
        scan_delay_s: float,
        event_logger: MissionEventLogger,
        backup_coordinator: BackupCoordinator,
    ) -> None:
        super().__init__(name=f"{drone.name}-worker", daemon=True)
        self.drone = drone
        self.targets = targets
        self.seed = seed
        self.scan_delay_s = scan_delay_s
        self.event_logger = event_logger
        self.backup_coordinator = backup_coordinator
        self.attempts: list[DetectionAttempt] = []
        self.failure: Optional[BaseException] = None

    def run(self) -> None:
        try:
            self.attempts = run_scout_mission(
                self.drone,
                self.targets,
                seed=self.seed,
                scan_delay_s=self.scan_delay_s,
                event_logger=self.event_logger,
                backup_coordinator=self.backup_coordinator,
            )
        except BaseException as exc:  # pragma: no cover - runtime defensive path
            self.failure = exc


def add_detection_arguments(parser: argparse.ArgumentParser) -> argparse.ArgumentParser:
    parser.add_argument(
        "--buildings-file",
        default=str(DEFAULT_BUILDINGS_FILE),
        help="Path to a text file with building targets formatted as name|lat|lon|high_or_low",
    )
    parser.add_argument(
        "--high-probability",
        type=float,
        default=DEFAULT_HIGH_PROBABILITY,
        help="Detection probability used for buildings marked as high",
    )
    parser.add_argument(
        "--low-probability",
        type=float,
        default=DEFAULT_LOW_PROBABILITY,
        help="Detection probability used for buildings marked as low",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Optional random seed for repeatable simulation results",
    )
    parser.add_argument(
        "--scan-delay",
        type=float,
        default=2.0,
        help="Seconds to wait before evaluating detection at each building",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=DEFAULT_ALTITUDE_M,
        help="Mission altitude in meters",
    )
    parser.add_argument(
        "--event-log",
        default=str(DEFAULT_EVENT_LOG),
        help="Path to the JSONL event log consumed by the live map",
    )
    return parser


def validate_probability(value: float, label: str) -> float:
    if not 0.0 <= value <= 1.0:
        raise ValueError(f"{label} must be between 0.0 and 1.0")
    return value


def load_building_targets(
    path: Path,
    altitude_m: float,
    high_probability: float,
    low_probability: float,
) -> list[BuildingTarget]:
    targets: list[BuildingTarget] = []
    probability_map = {
        "high": high_probability,
        "low": low_probability,
    }

    for line_number, raw_line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), start=1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue

        parts = [part.strip() for part in line.split("|")]
        if len(parts) != 4:
            raise ValueError(
                f"{path}:{line_number} must have exactly 4 fields: name|lat|lon|high_or_low"
            )

        name, lat_raw, lon_raw, probability_label = parts
        probability_key = probability_label.lower()
        if probability_key not in probability_map:
            raise ValueError(
                f"{path}:{line_number} has unsupported probability label {probability_label!r}; "
                "use 'high' or 'low'"
            )

        targets.append(
            BuildingTarget(
                name=name,
                lat=float(lat_raw),
                lon=float(lon_raw),
                altitude_m=altitude_m,
                probability=probability_map[probability_key],
                probability_label=probability_key,
            )
        )

    if len(targets) != EXPECTED_BUILDING_COUNT:
        raise ValueError(f"{path} must contain exactly {EXPECTED_BUILDING_COUNT} building entries")

    return targets


def assign_buildings_to_scouts(buildings: list[BuildingTarget]) -> dict[str, list[BuildingTarget]]:
    assignments = {drone_name: [] for drone_name in PRIMARY_DRONES}
    assigned_buildings: set[str] = set()

    for index, building in enumerate(buildings):
        if building.name in assigned_buildings:
            raise ValueError(f"Duplicate building assignment attempted for {building.name}")
        scout_name = PRIMARY_DRONES[index % len(PRIMARY_DRONES)]
        assignments[scout_name].append(building)
        assigned_buildings.add(building.name)

    return assignments


def distance_m(a: Position, b: Position) -> float:
    dx = (b.lon - a.lon) * 111320.0 * math.cos(math.radians((a.lat + b.lat) / 2.0))
    dy = (b.lat - a.lat) * 110540.0
    dz = b.alt - a.alt
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def prepare_for_mission(
    drone: DroneConnection,
    altitude_m: float,
    event_logger: MissionEventLogger,
) -> Position:
    drone.connect()
    home = drone.wait_for_position()
    print(
        f"{drone.name}: home position lat={home.lat:.6f}, "
        f"lon={home.lon:.6f}, alt={home.alt:.1f} m"
    )
    event_logger.log(
        "home_position",
        f"{drone.name} home position acquired",
        drone=drone.name,
        lat=home.lat,
        lon=home.lon,
        alt=home.alt,
    )
    drone.set_guided()
    event_logger.log("mode_change", f"{drone.name} switched to GUIDED", drone=drone.name)
    drone.arm()
    event_logger.log("arm", f"{drone.name} armed", drone=drone.name)
    drone.takeoff(altitude_m)
    event_logger.log(
        "takeoff_complete",
        f"{drone.name} reached takeoff altitude {altitude_m:.1f} m",
        drone=drone.name,
        altitude=altitude_m,
    )
    return home


def run_scout_mission(
    drone: DroneConnection,
    targets: list[BuildingTarget],
    *,
    seed: Optional[int],
    scan_delay_s: float,
    event_logger: MissionEventLogger,
    backup_coordinator: BackupCoordinator,
) -> list[DetectionAttempt]:
    rng = random.Random(seed)
    attempts: list[DetectionAttempt] = []

    prepare_for_mission(drone, targets[0].altitude_m, event_logger)

    for step, target in enumerate(targets, start=1):
        target_position = target.position()
        print(f"\n{drone.name}: flying to {target.name}")
        event_logger.log(
            "scan_move",
            f"{drone.name} flying to {target.name}",
            drone=drone.name,
            location=target.name,
            probability=target.probability,
            priority=target.probability_label,
            lat=target_position.lat,
            lon=target_position.lon,
            alt=target_position.alt,
        )
        drone.goto(target_position)
        drone.wait_until_close(target_position)
        event_logger.log(
            "scan_arrival",
            f"{drone.name} reached {target.name}",
            drone=drone.name,
            location=target.name,
        )

        if scan_delay_s > 0:
            print(f"{drone.name}: scanning at {target.name} for {scan_delay_s:.1f} s")
            event_logger.log(
                "scan_start",
                f"{drone.name} scanning {target.name}",
                drone=drone.name,
                location=target.name,
                duration=scan_delay_s,
            )
            time.sleep(scan_delay_s)

        random_value = rng.random()
        detected = random_value <= target.probability
        attempt = DetectionAttempt(
            scout_name=drone.name,
            step=step,
            building_name=target.name,
            probability=target.probability,
            random_value=random_value,
            detected=detected,
            position=target_position,
        )
        attempts.append(attempt)

        print(
            f"{drone.name}: {target.name} | probability={target.probability:.0%} | "
            f"random={random_value:.3f} | detected={'YES' if detected else 'NO'}"
        )
        event_logger.log(
            "scan_result",
            (
                f"{drone.name} scan result at {target.name}: "
                f"probability={target.probability:.0%}, random={random_value:.3f}, "
                f"detected={'YES' if detected else 'NO'}"
            ),
            drone=drone.name,
            location=target.name,
            probability=target.probability,
            priority=target.probability_label,
            random_value=random_value,
            detected=detected,
        )

        if detected:
            print(f"{drone.name}: person detected at {target.name}")
            event_logger.log(
                "person_detected",
                f"{drone.name} detected a person at {target.name}",
                drone=drone.name,
                location=target.name,
                lat=target_position.lat,
                lon=target_position.lon,
                alt=target_position.alt,
            )
            backup_coordinator.dispatch(target, drone.name)

    print(f"{drone.name}: mission finished after scanning assigned buildings")
    event_logger.log("scan_complete", f"{drone.name} finished scanning assigned buildings", drone=drone.name)
    return attempts


def main() -> None:
    parser = add_detection_arguments(
        argparse.ArgumentParser(
            description=(
                "Three primary drones scan six buildings loaded from a text file, and "
                "three backup drones respond to detections and wait at those locations."
            )
        )
    )
    args = parser.parse_args()

    high_probability = validate_probability(args.high_probability, "high probability")
    low_probability = validate_probability(args.low_probability, "low probability")
    event_logger = MissionEventLogger(Path(args.event_log))
    buildings = load_building_targets(
        Path(args.buildings_file),
        altitude_m=args.altitude,
        high_probability=high_probability,
        low_probability=low_probability,
    )
    assignments = assign_buildings_to_scouts(buildings)

    print("Loaded building targets:")
    for building in buildings:
        print(
            f"- {building.name}: lat={building.lat:.6f}, lon={building.lon:.6f}, "
            f"alt={building.altitude_m:.1f} m, probability={building.probability:.0%} ({building.probability_label})"
        )

    print("\nScout assignments:")
    for scout_name in PRIMARY_DRONES:
        assigned_names = ", ".join(target.name for target in assignments[scout_name])
        print(f"- {scout_name}: {assigned_names}")

    event_logger.log(
        "mission_start",
        "Mission started and building targets were assigned to scouts",
        buildings=[
            {
                "name": building.name,
                "lat": building.lat,
                "lon": building.lon,
                "alt": building.altitude_m,
                "probability": building.probability,
                "priority": building.probability_label,
            }
            for building in buildings
        ],
        assignments={
            scout_name: [target.name for target in scout_targets]
            for scout_name, scout_targets in assignments.items()
        },
    )

    backup_dispatchers = [
        BackupDispatcher(DroneConnection(drone_name, DRONE_PORTS[drone_name]), args.altitude, event_logger)
        for drone_name in BACKUP_DRONES
    ]
    backup_coordinator = BackupCoordinator(backup_dispatchers, event_logger)
    backup_coordinator.start()

    scout_workers = [
        ScoutWorker(
            DroneConnection(scout_name, DRONE_PORTS[scout_name]),
            assignments[scout_name],
            seed=None if args.seed is None else args.seed + index,
            scan_delay_s=args.scan_delay,
            event_logger=event_logger,
            backup_coordinator=backup_coordinator,
        )
        for index, scout_name in enumerate(PRIMARY_DRONES)
    ]

    for worker in scout_workers:
        worker.start()

    for worker in scout_workers:
        worker.join()

    backup_coordinator.finish()
    backup_coordinator.wait()

    failures = [worker.failure for worker in scout_workers if worker.failure is not None]
    if failures:
        raise RuntimeError("One or more scout missions failed") from failures[0]

    attempts = [attempt for worker in scout_workers for attempt in worker.attempts]
    detections = [attempt for attempt in attempts if attempt.detected]
    backup_results = backup_coordinator.results()

    print("\nMission summary:")
    for scout_name in PRIMARY_DRONES:
        for attempt in [item for item in attempts if item.scout_name == scout_name]:
            print(
                f"- {attempt.scout_name}: {attempt.building_name} | probability={attempt.probability:.0%} | "
                f"random={attempt.random_value:.3f} | detected={'YES' if attempt.detected else 'NO'}"
            )

    if backup_results:
        for result in backup_results:
            print(
                f"- {result.backup_name}: waiting at {result.building_name} "
                f"for detection by {result.source_scout} "
                f"(lat={result.position.lat:.6f}, lon={result.position.lon:.6f}, alt={result.position.alt:.1f} m)"
            )
    else:
        for backup_name in BACKUP_DRONES:
            print(f"- {backup_name}: stayed at its start position")

    event_logger.log(
        "mission_complete",
        f"Mission complete with {len(detections)} detection(s)",
        detections=len(detections),
        backup_dispatches=len(backup_results),
    )


if __name__ == "__main__":
    main()
