"""Validate four development gates, then observe each registered sixth-study spawn without a goal."""
import argparse
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import run_comparison as runner
from sixth import study
from worldchecked import preflight as native


def measure_all(folder, evidence, policy):
    manifest = runner.ROOT / policy["mission_manifest_path"]
    revision = evidence["autonomy_revision"]
    # Reuse the pinned fifth pilot's physical sources, image, and two calibration tests.
    # Acquisition uses the same passive capture routine; check its previous launch arguments too.
    old_manifest = runner.ROOT/"experiments/m6/worldchecked/missions.json"
    calibration = native.provenance(folder,old_manifest,revision,evidence["docker_image_id"],evidence["upstream"])
    previous = runner.read(old_manifest.with_name("protocol.json"))
    if any(previous[k] != policy[k] for k in ("candidate_launch","localization","navigation_tuning")):
        raise ValueError("passive observation launch differs from the registered deployment")
    if (runner.file_hash(manifest) != evidence["mission_manifest_sha256"]
            or runner.committed_file(revision,policy["mission_manifest_path"]) != manifest.read_bytes()
            or runner.read(folder/"qualification.json") != evidence):
        raise ValueError("different sixth-study geometry or development admission")
    calibration["manifest_sha256"] = evidence["mission_manifest_sha256"]
    starts = native.starts(manifest)
    expected = {f"start-{index+1:02d}" for index in range(len(starts))}
    if {p.name for p in folder.glob("start-*")} != expected:
        raise ValueError("missing or extra registered sixth-study spawn")
    decode = native.decoder()
    rows = []
    for index,xy in enumerate(starts):
        directory = folder/f"start-{index+1:02d}"
        row = {"start_index":index,"map_xy":list(xy),"world_xy":list(native.world_xy(xy)),"start_yaw_rad":0.}
        try:
            row.update(native.measure(directory,xy,decode))
            if runner.read(directory/"capture.json") != {"exit_code":0} or runner.read(directory/"installed.json") != native.WAREHOUSE:
                raise ValueError("incomplete capture or unexpected physical world")
        except (OSError,ValueError,KeyError,sqlite3.DatabaseError) as exc:
            row.update(clear=False, reason=str(exc))
        if "bag_sha256" not in row:
            row["bag_sha256"] = {f.name:runner.file_hash(f) for f in sorted((directory/"bag").glob("*")) if f.is_file()}
        for name in ("installed","capture"):
            source = directory/(name+".json")
            if source.is_file():
                row[name+"_sha256"] = runner.file_hash(source)
        rows.append(row)
    name = "seventh" if policy["schema"] == "m6-warehouse-seventh-v1" else "sixth"
    return {**calibration,"qualification_sha256":runner.file_hash(folder/"qualification.json"),
            "scope":f"{name} study registered no-goal spawn readiness",
            "world_model_sha256":native.WAREHOUSE,"observations":rows,
            "verdict":"passed" if all(r["clear"] for r in rows) else "failed"}


def verify(folder,evidence,policy):
    result = measure_all(folder,evidence,policy)
    if result["verdict"] != "passed" or result != runner.read(folder/"report.json"):
        raise ValueError("sixth-study spawn observations failed raw verification")
    return runner.file_hash(folder/"report.json")


def main(study_module=study, operations_option="--sixth-operations"):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--confirmation-gate",required=True)
    parser.add_argument(operations_option,required=True)
    args = parser.parse_args()
    policy = runner.read(study_module.PROTOCOL)
    evidence,_ = study_module.admission(args,policy)
    folder = args.out.resolve()
    if folder.parent.exists() and any(p.name != "physical-worker.lock" for p in folder.parent.iterdir()):
        raise ValueError("sixth preflight requires a separate new study root")
    folder.mkdir(parents=True,exist_ok=False)
    runner.save(folder/"qualification.json",evidence)
    for name in ("autonomy.sha","upstream.sha","registered-contact-tests.json","contact-calibration.log"):
        shutil.copyfile(args.environment/name,folder/name)
    shutil.copyfile(args.environment.parent/"docker-image-id",folder/"docker-image-id")
    manifest = runner.ROOT/policy["mission_manifest_path"]
    for index,_ in enumerate(native.starts(manifest)):
        directory = folder/f"start-{index+1:02d}"
        directory.mkdir()
        cmd = [sys.executable,str(Path(native.__file__).resolve()),"--manifest",str(manifest),"--out",str(directory),
               "--capture-index",str(index)]
        with (directory/"capture.log").open("x") as log:
            status = subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT).returncode
        runner.save(directory/"capture.json",{"exit_code":status})
        print(f"Readiness {index+1}/8 sealed",flush=True)
    result = measure_all(folder,evidence,policy)
    runner.save(folder/"report.json",result)
    print("Registered readiness "+result["verdict"],flush=True)
    if result["verdict"] != "passed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
