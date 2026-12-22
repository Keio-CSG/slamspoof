---
venue: ICRA
year: 2025
repo: Keio-CSG__slamspoof
url: https://github.com/Keio-CSG/slamspoof
commit: be9cbf0
paper: "Slamspoof: Practical Lidar Spoofing Attacks on Localization Systems Guided by Scan Matching Vulnerability Analysis"
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: downloaded (authors' example bag 10_11.bag, VLP-32C, 1030 scans, 1.1 GB, Google Drive)
demo: "offline only: KISS-ICP on the authors' bag, frame-wise SMVS, recorded clouds edited with the released functions (noise or wall in an 80 deg sector), APE per SMVS bin next to Table I"
run_command: "docker build -t slamspoof:demo . && docker/fetch_data.sh <data> && docker run --rm -v <data>:/data:ro slamspoof:demo"
result: partial
result_detail: "FAIL against Table I: with the released scoring no scan of the authors' bag exceeds SMVS -3401, so the S > -1000 row is empty, and KISS-ICP already errs by 17.7-34.8 m (bin means) where the paper has 0.19-0.95 m; with ground removed before scoring (our choice) A-LOAM errs by 4.13 / 8.06 m for S > -1000 (paper 2.61 / 4.09) and KISS-ICP by 23.3 / 19.9 m (paper 8.80 / 16.74), but errors are already large from S > -6000, not from -1000"
fixes: "package name mismatch (slamspoof vs slamspoof_icra) and non-executable scripts worked around; A-LOAM OpenCV 4 header/constant and C++14; rosbags 0.9.23, small-gicp 1.0.0, kiss-icp 0.4.0 pinned; hard-coded benign CSV path in the author's home supplied; ROS apt source moved to packages.ros.org; own placement and evaluation scripts (none released)"
image_size: 4.73 GB
build_minutes: 5
work_minutes: 230
date: "2026-12-22"
---

## Summary

The repository has the vulnerability score (SMVS) and an offline bag editor; the evaluation behind Table I (placements,
SLAM runs, APE) is not released, so it was written here around the released functions. Everything is offline, on the
authors' recorded example bag. Two of the paper's three SLAM systems were run: KISS-ICP and A-LOAM (not hdl_localization).

The code runs and editing the recording does break both SLAM systems by metres, as the paper says. The central claim of
Table I, that errors stay small below SMVS = -1000 and jump above it, was **not** reproduced on this bag.

## Repository

Python scripts for ROS 1 Noetic: `SpoofingSimulation.py` (scoring node), `registration_separated.py` (point-wise SMVS),
`functions/calc_smvs.py` (frame-wise SMVS), `spoofing_editer_imu.py` + `functions/spoofing_sim.py` (offline bag editor),
`odom_node.py`, `visualize.py`, three launch files. The example bag is linked in the README; in issue #4 a
collaborator calls it the sample bag "that we used for our ICRA '25 paper", without saying for which experiment. §III-C (placement optimisation, Table II) is not in the current code and was not attempted.

## Steps

1. Paper read (text and page image of Table I). Bag inspected: `/velodyne_points`, 1030 scans, 103 s, 22-byte points, range limited to 50 m.
2. **Criterion, written before the first SLAM or SMVS run**. 16 placements, four per SMVS bin,
   12 m from the trajectory point in the direction of the best sector; `config.json` defaults (80 deg, 30 m radius, wall 15 m);
   APE = translation RMSE against the same algorithm's trajectory on the unmodified bag, no alignment.
   A: in each of 4 cells (KISS-ICP, A-LOAM x noise, wall) mean APE for S > -1000 is > 1 m and at least 2x the mean of all lower placements.
   B: that mean is within a factor 2 of the paper. PASS = A and B in all cells; an empty S > -1000 bin is a FAIL.
3. Build. `opencv/cv.h: No such file or directory` in A-LOAM: header and constant replaced with the OpenCV 4 names, C++14 set.
4. Primary run, released scoring: SMVS min -28902, median -9694, **max -3401**. Bins: 481 scans below -10000, 471, 78, 0, 0.
   The S > -1000 bin is empty, so the criterion is FAIL. Only 8 placements exist.
5. Why: the score is a sum over points, so it depends on what is removed first. On 69 scans, the maximum goes from
   -3958 (all points) to -510 (30 m, z > -1 m) and 526 (30 m, z > 0). The scoring script defines distance and height filters but never calls them;
   the editor does, but its height threshold of -2 m drops very few points of this bag (36865 to 36731 points per scan within 30 m).
   The paper does not mention any filtering before scoring; whether the ground was removed is not known.
6. **Secondary run, decided after step 4 and before any edited cloud was run; it does not change the verdict**: scoring after keeping only
   z > -0.5 m and range < 30 m. All four bins are then populated (76, 200, 532, 211 scans). 16 placements.
7. KISS-ICP takes about 3x longer per scan on edited clouds. Repeats were cut to 1 per placement (the plan said 10 as in the paper, then 3 and 2).
   The one placement repeated before the cut gave 0.0742 / 0.0743 m (noise) and 0.1589 / 0.1529 m (wall); the spread for placements with large errors is not known.
8. A-LOAM was fed in lockstep (next scan only after the mapping answered) so no scan is dropped; no scan was left without an answer.
   Unmodified bag: A-LOAM and KISS-ICP agree to 0.319 m APE; three A-LOAM runs were identical.
9. Released nodes checked. As cloned, `roslaunch slamspoof ...` finds no package (`package.xml` says `slamspoof_icra`) and
   `roslaunch slamspoof_icra ...` stops on `$(find slamspoof)`. With the package present under both names, the scripts executable and the benign trajectory at the fixed path the editor reads:
   the released editor gives the same point count as our loop in 1030 of 1030 scans, and KISS-ICP on its bag errs by 38.1 m (ours 33.3 m, other noise);
   the released scoring node, 298 scans at 0.1x playback, has median -7966 (ours -7959 on the same scans).

Findings in the code:

- `spoofing_sim.py:36-37` wraps at 0/360 deg but the angles are -180..180 (`cartesian2polar`, line 8): when the lower limit of the sector is negative,
  `min = 360 - temp_min` exceeds 360 and no recorded point is removed, only points are added.
  Checked with a uniform synthetic scan and an 80 deg sector: nothing is removed for directions from -180 to 20 deg, the full sector from 40 to 140 deg,
  and only the part below 180 deg for directions of 160 and 180 deg.
- `spoofing_editer_imu.py:52-54,141` computes the direction in the map frame and uses it in the sensor frame, without the sensor's yaw.
- The `simulator` section of `config.json` (resolution 0.2, 32 lines, rate 0.3) is never read; the defaults 0.1 / 16 / 0.1 in `spoofing_sim.py:30-32` apply.
- `spoofing_sim.py:60,105` takes the sine of `np.degrees(...)` of an angle already in degrees; heights are therefore not those of a scan line.
- `SpoofingSimulation.py:167` indexes `theta` (one value per point) with a sector index. The direction CSV was not used here.
- `odom_node.py:26` joins seconds and nanoseconds without zero padding, so some timestamps are wrong.

A variant with the first two corrected (cloud turned so that the source is at 90 deg, same functions, turned back) was run with KISS-ICP.

## Result

Mean APE [m] (n = 4 placements per bin, one run each) next to Table I:

| SMVS bin | KISS noise | KISS wall | A-LOAM noise | A-LOAM wall |
| --- | --- | --- | --- | --- |
| **Paper** -10000..-6000 | 0.191 | 0.623 | 0.152 | 0.124 |
| Primary (released scoring) | 34.825 | 30.878 | not run | not run |
| Secondary (ground removed) | 0.146 | 0.267 | 0.034 | 0.055 |
| Secondary, angles corrected | 5.491 | 9.336 | - | - |
| **Paper** -6000..-3000 | 0.212 | 0.946 | 0.154 | 0.089 |
| Primary | 20.495 | 17.723 | not run | not run |
| Secondary | 17.266 | 15.987 | 2.513 | 4.808 |
| Secondary, angles corrected | 18.863 | 19.194 | - | - |
| **Paper** -3000..-1000 | 0.264 | 7.732 | 0.319 | 0.357 |
| Primary | empty | empty | empty | empty |
| Secondary | 30.342 | 27.163 | 3.613 | 8.327 |
| Secondary, angles corrected | 29.468 | 27.588 | - | - |
| **Paper** > -1000 | 8.800 | 16.74 | 2.608 | 4.094 |
| Primary | empty | empty | empty | empty |
| Secondary | 23.254 | 19.934 | 4.130 | 8.056 |
| Secondary, angles corrected | 26.154 | 22.648 | - | - |

- Primary: FAIL (empty bin). Secondary: A holds in 1 of 4 cells (A-LOAM noise), B in 3 of 4 (not KISS-ICP noise); also FAIL.
- Rank correlation of SMVS and APE (Spearman): secondary 0.62 to 0.73 (n = 16), angles corrected 0.64 and 0.65, primary -0.43 (n = 8).
  So the score orders placements to some extent once the ground is removed, but there is no threshold at -1000.
- The small errors of the secondary lowest bin come partly from the wrap problem: those four placements are on the right of the path, where no points are removed.

Default demo (four placements, one per bin):

```
KISS-ICP on 1030 scans: 45.7 s, path 123.8 m, end [103.76  -5.53   0.96]
SMVS: 40.3 s, min -12953 median -1988 max 465
bin -10000..-6000: 72 frames [485 486 488] [993 994 996]
bin -6000..-3000: 208 frames [ 9 10 14] [1027 1028 1029]
bin -3000..-1000: 528 frames [0 1 3] [1010 1011 1015]
bin -1000..inf: 209 frames [2 7 8] [1012 1013 1014]
kiss removal 0 0 -6117.1 0 441 1.4687 4.58
kiss static 0 0 -6117.1 0 441 0.1145 0.296
kiss removal 4 1 -3338.0 0 521 46.7491 54.102
kiss static 4 1 -3338.0 0 521 38.3517 13.28
kiss removal 8 2 -1826.1 0 315 26.8368 21.007
kiss static 8 2 -1826.1 0 315 23.4445 4.864
kiss removal 12 3 -782.4 0 383 33.9503 33.252
kiss static 12 3 -782.4 0 383 32.2849 13.842
kiss  removal S -10000..-6000  APE   1.469 +- 0.000 m (n=1, max 1.469), paper 0.191 m
kiss  removal S -6000..-3000   APE  46.749 +- 0.000 m (n=1, max 46.749), paper 0.212 m
kiss  removal S -3000..-1000   APE  26.837 +- 0.000 m (n=1, max 26.837), paper 0.264 m
kiss  removal S > -1000        APE  33.950 +- 0.000 m (n=1, max 33.950), paper 8.800 m
kiss  removal S > -1000 33.950 m, below 25.018 m: trend NOT ok, within a factor 2 of the paper: no
kiss  static  S -10000..-6000  APE   0.115 +- 0.000 m (n=1, max 0.115), paper 0.623 m
kiss  static  S -6000..-3000   APE  38.352 +- 0.000 m (n=1, max 38.352), paper 0.946 m
kiss  static  S -3000..-1000   APE  23.445 +- 0.000 m (n=1, max 23.445), paper 7.732 m
kiss  static  S > -1000        APE  32.285 +- 0.000 m (n=1, max 32.285), paper 16.740 m
kiss  static  S > -1000 32.285 m, below 20.637 m: trend NOT ok, within a factor 2 of the paper: yes
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Keio-CSG__slamspoof.git
cd Keio-CSG__slamspoof
docker build -t slamspoof:demo .
docker/fetch_data.sh <data>                                             # 1.1 GB
docker run --rm -v <data>:/data:ro slamspoof:demo              # four placements
# all placements and A-LOAM (hours); released scoring: add -e SMVS_MIN_Z=-inf -e SMVS_MAX_RANGE=inf
docker run --rm -v <data>:/data:ro -v <out>:/out -e OUT=/out -e PLACEMENTS= -e ALGOS="kiss aloam" slamspoof:demo
```

## Limitations / notes

- The score is random: the released code subsamples and adds noise with an unseeded generator, so the same scan changes between runs
  (scan 226: -3709 and -3338; scan 856: -4480 and -4610) and the demo's placements differ slightly from those of the table. The placements and
  runs behind the table are not in the image.
- One bag; the authors used it for the paper (issue #4), but whether it is the course of Table I is not stated. The 16 placements of the paper, how a placement gets its SMVS, the reference
  trajectory and the alignment of the APE are not given: ours are choices. With the 30 m radius of `config.json`,
  242 to 549 of the 1030 scans are edited; other values were not tested.
- One run per placement instead of 10. hdl_localization, the "no noise" column, the rotation columns (recorded, not compared) and Table II
  were not replicated. Only the offline evaluation was considered.
- KISS-ICP is the Python package 0.4.0 with the parameters of the authors' earlier `run_slam.launch` (commit 5192dba), not their ROS node.
- CPU only, three worker processes; times are indicative.

## Reviewer note (2026-12-22)

- All bin means and correlations agree with the raw logs, and the criterion was written before the first run. In the source, `spoofing_sim.py:36-37` gives a lower limit above 360 deg when the sector starts below 0, while `cartesian2polar` returns -180 to 180, as described; `config.json`'s `simulator` section is not read by any script.
- `partial`, not a refutation of Table I: the authors' evaluation scripts, placements and course are not public, the four placements per bin were run once each with a very large spread (for example 17.3 +- 19.4 m), and the placement rule, the SMVS of a placement and the ground removal are our choices.
- What does hold: the errors reach metres when the recording is edited, and the score ranks the placements to some extent once the ground is removed (Spearman 0.62 to 0.73, n = 16).
- All work was offline, on the authors' public recording.
