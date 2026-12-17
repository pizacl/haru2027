"""Check the estimator over all physics steps, including pickup and braking."""
import csv
import math
from pathlib import Path
import struct
import sys


def check(directory):
    def read(name):
        with (directory / name).open(newline="") as stream:
            yield from csv.DictReader(stream)

    def errors(name):
        for index, row in enumerate(read(name), start=1):
            if abs(float(row["time_s"]) - index * .002) > 1e-7:
                raise ValueError(f"{name} lost a physics sample at {index}")
            error = 1000 * math.hypot(float(row["x_m"]) - float(row["odom_x_m"]),
                                      float(row["y_m"]) - float(row["odom_y_m"]))
            yaw = math.remainder(float(row["yaw_rad"]) - float(row["odom_yaw_rad"]), math.tau)
            if not math.isfinite(error + yaw):
                raise ValueError(f"invalid pose in {name}")
            yield error, abs(yaw)

    estimate = list(errors("odometry.csv"))
    wheel = list(errors("wheels.csv"))
    if len(estimate) != len(wheel) or not estimate:
        raise ValueError("missing synchronized wheel estimates")
    rms = math.sqrt(sum(x*x for x, _ in estimate) / len(estimate))
    peak = max(x for x, _ in estimate)
    yaw = max(angle for _, angle in estimate)
    raw = math.sqrt(sum(x*x for x, _ in wheel) / len(wheel))
    print(f"iEKF {rms:.3f} mm RMS, peak {peak:.3f} mm, {1000*yaw:.3f} mrad. "
          f"Wheels {raw:.3f} mm RMS.")
    if not (.001 < rms < 1 and peak < 3 and yaw < .002 and raw > 5*rms):
        raise ValueError("localization accuracy regression or alias of ground truth")
    scans = list(read("scans.csv"))
    if len(scans) != 1 + math.floor((len(estimate) * .002 - .01875) / .025):
        raise ValueError("wrong number of scans")
    with (directory / "points.bin").open("rb") as recorded:
        header = struct.Struct("<I6d")
        for scan, frame in zip(scans, read("scan_frames.csv"), strict=True):
            n, available, reference, x, y, yaw, bias = header.unpack(recorded.read(header.size))
            if (n != int(scan["returns"]) or abs(reference - float(scan["reference_s"])) > 1e-8
                    or abs(available - float(frame["time_s"])) > 1e-8
                    or not math.isfinite(x+y+yaw+bias)):
                raise ValueError("scan and MuJoCo replay have different timestamps or sizes")
            payload = recorded.read(n * 17)
            if len(payload) != n * 17 or sum(payload[16::17]) != int(scan["inliers"]):
                raise ValueError("unexpected number of inliers in recorded points")
        if recorded.read(1):
            raise ValueError("unpaired LiDAR records")
    for index, scan in enumerate(scans):
        if abs(float(scan["start_s"]) - index * .025) > 1e-7:
            raise ValueError("incorrect scan timestamp")
        if not (scan["accepted"] == "1" and 10 <= int(scan["inliers"]) <= int(scan["returns"]) <= 1081
                and 1 <= int(scan["iterations"]) <= 6):
            raise ValueError(f"invalid nominal scan update {index}")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
