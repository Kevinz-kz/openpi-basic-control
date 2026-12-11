"""The 1 kHz control log an FR3 node writes to FR3Connection.log_path."""

import json
from pathlib import Path

import numpy as np

FORMAT = "openpi_control.fr3_log"


def read_fr3_log(path: str | Path) -> tuple[dict, np.ndarray]:
    """The log's header and one structured record per control cycle.

    The header names the fields in order and carries the law the node ran
    under "metadata". Each record holds libfranka's measured state (q, dq,
    tau_J, dtau_J, tau_ext, theta, dtheta), the law's joint target and output
    torque (q_target, tau_command, both without gravity), tau_J_d (the torque
    that left libfranka the cycle before, after its low-pass and rate limit),
    and libfranka's gravity and Coriolis torques at that state. monotonic_ns is
    CLOCK_MONOTONIC, the clock of Python's time.monotonic_ns. A record cut off
    when the node stopped is left out.
    """
    path = Path(path)
    with path.open("rb") as stream:
        header = json.loads(stream.readline())
        offset = stream.tell()
    if header.get("format") != FORMAT or header.get("version") != 1:
        raise ValueError(f"{path} is not a version 1 FR3 log")
    dtype = np.dtype(
        [
            (name, kind, (count,) if count > 1 else ())
            for name, kind, count in header["fields"]
        ]
    )
    if dtype.itemsize != header["record_bytes"]:
        raise ValueError(
            f"{path}: fields describe {dtype.itemsize}-byte records, "
            f"the node wrote {header['record_bytes']}"
        )
    count = (path.stat().st_size - offset) // dtype.itemsize
    return header, np.fromfile(path, dtype=dtype, count=count, offset=offset)
