"""Audit the public Molinaro 34-subject corpus; no fitting or hardware I/O.

The supplied enc_velo is differentiated/filtered position, NOT independent
motor velocity. This tool deliberately does not emit a deployment parameter set.
Run with the project .venv (numpy). Downloads require explicit --download.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import random
import time
import urllib.request
import zipfile

import numpy as np

RECORD_URL = "https://zenodo.org/api/records/10849318"
SUBJECTS = [f"AB{i:02}" for i in range(1, 35)]
EXO_FIELDS = ["time", "enc_angle_l", "enc_angle_r", "enc_velo_l", "enc_velo_r"]
GP_FIELDS = ["time", "gp_hs_l", "gp_hs_r"]


def digest(path: Path, algorithm: str) -> str:
    h = hashlib.new(algorithm)
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def download_file(entry: dict, folder: Path, timeout_s: float) -> dict:
    name = entry["key"]
    if Path(name).name != name:
        raise ValueError("Unsafe archive filename")
    path = folder / name
    algorithm, expected = entry["checksum"].split(":", 1)
    if not (path.is_file() and path.stat().st_size == entry["size"] and
            digest(path, algorithm) == expected):
        partial = path.with_suffix(path.suffix + ".partial")
        started = time.monotonic()
        last_error = None
        while time.monotonic() - started < timeout_s:
            offset = partial.stat().st_size if partial.exists() else 0
            if offset == entry["size"]:
                break
            if offset > entry["size"]:
                raise ValueError(f"Oversize partial: {name}")
            request = urllib.request.Request(entry["links"]["self"],
                                             headers={"Range": f"bytes={offset}-"})
            try:
                with urllib.request.urlopen(request, timeout=30) as response:
                    # Never append a full response when the server ignores Range.
                    resume = response.status == 206
                    if resume and not response.headers.get("Content-Range", "").startswith(f"bytes {offset}-"):
                        raise ValueError("Unexpected Content-Range")
                    with partial.open("ab" if resume else "wb") as output:
                        while time.monotonic() - started < timeout_s:
                            block = response.read1(1024 * 1024)
                            if not block:
                                break
                            output.write(block)
                if partial.stat().st_size == entry["size"]:
                    break
            except (OSError, TimeoutError) as error:
                last_error = error
                time.sleep(2)
        if not partial.exists() or partial.stat().st_size != entry["size"]:
            raise TimeoutError(f"Download incomplete after {timeout_s}s; resumable partial retained: {name}; {last_error}")
        if partial.stat().st_size != entry["size"] or digest(partial, algorithm) != expected:
            raise ValueError(f"Checksum/size mismatch: {name}")
        partial.replace(path)
    return {"name": name, "bytes": path.stat().st_size,
            "publisher_checksum": entry["checksum"], "sha256": digest(path, "sha256")}


def subject_split() -> dict:
    # Stratify by documented collection phase; never inspect outcomes to split.
    rng = random.Random(20261125)
    splits = {"train": [], "validation": [], "test": []}
    for first, last, n_train, n_validation in [(1, 9, 5, 2), (10, 14, 3, 1),
                                               (15, 24, 6, 2), (25, 34, 6, 2)]:
        group = [f"AB{i:02}" for i in range(first, last + 1)]
        rng.shuffle(group)
        splits["train"].extend(group[:n_train])
        splits["validation"].extend(group[n_train:n_train + n_validation])
        splits["test"].extend(group[n_train + n_validation:])
    for members in splits.values():
        members.sort()
    assert sorted(sum(splits.values(), [])) == SUBJECTS
    return {"schema": 1, "seed": 20261125, "stratification": "documented_collection_phase",
            "scope": "all trials and both legs of each subject remain together",
            "fitting_started": False, "subjects": splits}


def read_columns(archive: zipfile.ZipFile, name: str, fields: list[str]) -> np.ndarray:
    with archive.open(name) as stream:
        with io.TextIOWrapper(stream, encoding="utf-8-sig") as text:
            header = text.readline().strip().split(",")
            missing = set(fields) - set(header)
            if missing:
                raise ValueError(f"{name}: missing {sorted(missing)}")
            return np.loadtxt(text, delimiter=",", usecols=[header.index(f) for f in fields], ndmin=2)


def inspect_archive(path: Path) -> dict:
    rows = []
    with zipfile.ZipFile(path) as archive:
        names = set(archive.namelist())
        exos = sorted(name for name in names if PurePosixPath(name).name == "exo.csv"
                      and not name.startswith("__MACOSX/"))
        if not exos:
            raise ValueError(f"No exo.csv in {path.name}")
        for name in exos:
            trial_path = PurePosixPath(name).parent
            gp_name = str(trial_path / "gp.csv")
            if gp_name not in names:
                raise ValueError(f"Missing gp.csv for {trial_path}")
            exo, gp = read_columns(archive, name, EXO_FIELDS), read_columns(archive, gp_name, GP_FIELDS)
            t = exo[:, 0]
            dt = np.diff(t)
            same_time = exo.shape[0] == gp.shape[0] and np.array_equal(t, gp[:, 0])
            time_ok = bool(np.isfinite(t).all() and (dt > 0).all())
            row = {"trial": trial_path.name, "samples": len(t), "synced_time_columns": same_time,
                   "monotonic_finite_time": time_ok,
                   "time_start_s": float(t[0]), "time_end_s": float(t[-1]),
                   "dt_median_s": float(np.median(dt)) if len(dt) else None,
                   "dt_min_s": float(dt.min()) if len(dt) else None,
                   "dt_max_s": float(dt.max()) if len(dt) else None,
                   "negative_start_allowed": bool(t[0] < 0),
                   "motor_reported_velocity_available": False,
                   "hardware_source_counter_available": False,
                   "raw_sample_timing_recoverable": False, "side": {}}
            for side, q_col, v_col, p_col in [("left", 1, 3, 1), ("right", 2, 4, 2)]:
                q, v, p = exo[:, q_col], exo[:, v_col], gp[:, p_col]
                kinematics = np.isfinite(q) & np.isfinite(v)
                label = np.isfinite(p) & (p >= 0) & (p <= 1)
                row["side"][side] = {
                    "finite_position_samples": int(np.isfinite(q).sum()),
                    "finite_dataset_velocity_samples": int(np.isfinite(v).sum()),
                    "finite_hs_reference_samples": int(np.isfinite(p).sum()),
                    "hs_reference_out_of_range_samples": int((np.isfinite(p) & ~label).sum()),
                    "joint_label_available_samples": int((kinematics & label).sum()) if same_time else None,
                    # Availability is NOT valid gait/complete-cycle coverage.
                    "phase_evaluation_eligible": "not_yet_segmented",
                }
            rows.append(row)
    return {"subject": path.stem, "trials": rows, "trial_count": len(rows),
            "samples": sum(r["samples"] for r in rows)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--download", action="store_true")
    parser.add_argument("--download-timeout-seconds", type=float, default=300)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--subjects", nargs="+", choices=SUBJECTS, default=SUBJECTS)
    args = parser.parse_args()
    if not np.isfinite(args.download_timeout_seconds) or args.download_timeout_seconds <= 0:
        parser.error("--download-timeout-seconds must be positive and finite")
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    metadata = folder / "zenodo-record.json"
    if not metadata.exists():
        with urllib.request.urlopen(RECORD_URL, timeout=30) as response:
            metadata.write_bytes(response.read())
    record = json.loads(metadata.read_text())
    entries = {entry["key"]: entry for entry in record["files"]}
    if set(entries) != {f"{s}.zip" for s in SUBJECTS} | {"README.md"}:
        raise ValueError("Unexpected corpus version/file inventory")
    split_path = folder / "subject_split.json"
    splits = subject_split()
    if split_path.exists() and json.loads(split_path.read_text()) != splits:
        raise ValueError("Existing split differs; do not silently repartition")
    split_path.write_text(json.dumps(splits, indent=2) + "\n")
    failures = []
    downloads = []
    if args.download:
        requested = [entries[f"{s}.zip"] for s in args.subjects] + [entries["README.md"]]
        with ThreadPoolExecutor(max_workers=max(1, min(34, args.workers))) as pool:
            futures = {pool.submit(download_file, entry, folder, args.download_timeout_seconds): entry["key"]
                       for entry in requested}
            for future in as_completed(futures):
                name = futures[future]
                try:
                    downloads.append(future.result())
                    print("VERIFIED", name, flush=True)
                except Exception as error:
                    failures.append({"file": name, "error": str(error)})
                    print("FAILED", name, str(error), flush=True)
    subjects = []
    verified_archives = []
    for subject in args.subjects:
        path = folder / f"{subject}.zip"
        if not path.exists():
            failures.append({"file": path.name, "error": "not downloaded"})
            continue
        entry = entries[path.name]
        algorithm, expected = entry["checksum"].split(":", 1)
        if path.stat().st_size != entry["size"] or digest(path, algorithm) != expected:
            failures.append({"file": path.name, "error": "size/checksum mismatch"})
            continue
        verified_archives.append({"name": path.name, "bytes": path.stat().st_size,
                                  "publisher_checksum": entry["checksum"],
                                  "sha256": digest(path, "sha256")})
        try:
            result = inspect_archive(path)
            subjects.append(result)
            print("INSPECTED", subject, result["trial_count"], "trials", result["samples"], "samples", flush=True)
        except Exception as error:
            failures.append({"file": path.name, "error": str(error)})
    summary = {"schema": 1, "doi": record["doi"], "record": RECORD_URL,
               "publisher_file_count": len(entries), "expected_subject_count": 34,
               "requested_subjects": args.subjects, "inspected_subject_count": len(subjects),
               "trial_count": sum(s["trial_count"] for s in subjects),
               "sample_count": sum(s["samples"] for s in subjects),
               "dataset_velocity_provenance": "backward_difference_causal_2nd_order_10Hz_Butterworth",
               "motor_velocity_ablation": "not_available_requires_RS01_bench_data",
               "deployment_thresholds_validated": False, "mapping_fitted": False,
               "downloads": downloads, "verified_archives": verified_archives,
               "failures": failures, "subjects": subjects}
    (folder / "data_audit.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: v for k, v in summary.items() if k not in ["downloads", "verified_archives", "subjects"]}, indent=2))
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
