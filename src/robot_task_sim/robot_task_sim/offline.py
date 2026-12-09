"""Command-line tools that need no ROS graph:
  ros2 run robot_task_sim offline run <scenario> --out <dir>         full study
  ros2 run robot_task_sim offline urdf <scenario>                    print the UR5e+tool URDF
  ros2 run robot_task_sim offline urscript <scenario> <stage>        write a UR program (.script)
  ros2 run robot_task_sim offline encrypt <part.stl> <part.stl.enc>  encrypt a customer mesh"""
import argparse
import time

from robotsim import report, runner


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run"); r.add_argument("scenario"); r.add_argument("--out", default="out")
    r.add_argument("--trials", type=int); r.add_argument("--no-sweeps", action="store_true")
    e = sub.add_parser("encrypt"); e.add_argument("src"); e.add_argument("dst")
    u = sub.add_parser("urdf"); u.add_argument("scenario"); u.add_argument("--tool", default="nutrunner")
    s = sub.add_parser("urscript", help="write a UR program (.script) for one stage")
    s.add_argument("scenario"); s.add_argument("stage"); s.add_argument("--out", default="")
    s.add_argument("--time-scale", type=float, default=1.0); s.add_argument("--lift-mm", type=float, default=0.0)
    a = ap.parse_args()
    if a.cmd == "encrypt":
        from robotsim.parts import encrypt_file
        print(f"export ROBOTSIM_PART_KEY='{encrypt_file(a.src, a.dst)}'   # keep in a secret manager")
    elif a.cmd == "urscript":
        from robotsim import ur_program
        plan = ur_program.plan_stage(runner.load_scenario(a.scenario), a.stage, lift_mm=a.lift_mm)
        for w in ur_program.check_limits(plan, time_scale=a.time_scale):
            print("WARNING:", w)
        out = a.out or f"rts_{a.stage}.script"
        with open(out, "w") as fh:
            fh.write(ur_program.to_urscript(plan, time_scale=a.time_scale))
        print(f"wrote {out} ({len(plan['t'])} waypoints, {plan['t'][-1]*a.time_scale:.1f} s)")
    elif a.cmd == "urdf":
        from robotsim.robot import RobotConfig
        from robotsim.urdf import make_urdf
        print(make_urdf(RobotConfig.from_dict(runner.load_scenario(a.scenario).get("robot", {})), a.tool))
    else:
        t = time.time()
        run = runner.run_scenario(runner.load_scenario(a.scenario), a.out, trials=a.trials, do_sweeps=not a.no_sweeps)
        an = report.analyze(run)
        report.write(run, an, a.out)
        print(f"Done in {time.time()-t:.0f}s. Report: {a.out}/report.md")


if __name__ == "__main__":
    main()
