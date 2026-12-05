"""Inject errors into temporary source copies; every mutant must fail an assertion."""
import argparse
from pathlib import Path
import subprocess
parser=argparse.ArgumentParser()
parser.add_argument("--cc",default="gcc")
args=parser.parse_args()
root=Path(__file__).resolve().parents[1]
out=root/"build"/"world-mutations"
out.mkdir(parents=True,exist_ok=True)
world=(root/"Core/world/world.c").read_text(encoding="utf-8")
pose=(root/"Core/pose/pose.c").read_text(encoding="utf-8")
cases=[
 ("rotation_sign", "world", "reference.x_mm+c*body.x_mm-s*body.y_mm", "reference.x_mm+c*body.x_mm+s*body.y_mm"),
 ("use_unavailable_yaw", "world", "(Pose){t->x_mm,t->y_mm,0.0f}", "(Pose){t->x_mm,t->y_mm,t->yaw_cdeg*(PI/18000.0f)}"),
 ("stale_boundary", "world", ">=WORLD_STALE_MS", ">WORLD_STALE_MS"),
 ("current_instead_of_frame", "pose", "*reference=frame_reference", "*reference=current"),
 ("history_rewrite", "pose", "if((int32_t)(history[i].ms-frame_ms)<0) continue;", "if(0) continue;"),
]
for name,kind,old,new in cases:
    original=world if kind=="world" else pose
    assert old in original
    file=out/(name+".c")
    file.write_text(original.replace(old,new),encoding="utf-8")
    sources=[str(file) if kind=="world" else "Core/world/world.c", str(file) if kind=="pose" else "Core/pose/pose.c", "Core/motion/motion.c", "test/world_host_check.c"]
    exe=out/(name+".exe")
    includes=["Core/world","Core/pose","Core/comm","Core/motion","Board","Hardware/servo"]
    subprocess.run([args.cc,"-std=c11","-O2",*["-I"+x for x in includes],*sources,"-lm","-o",str(exe)],cwd=root,check=True)
    result=subprocess.run([str(exe)],cwd=root,capture_output=True,text=True,timeout=45)
    (out/(name+".txt")).write_text(result.stdout+result.stderr,encoding="utf-8")
    if result.returncode==0 or "Assertion" not in result.stderr:
        raise RuntimeError("Mutant not caught by assertion: "+name+" output="+result.stderr)
    print("CAUGHT "+name,flush=True)
print("PASS: all 5 injected errors caught; production files unchanged")
