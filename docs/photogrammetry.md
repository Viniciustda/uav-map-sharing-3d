<!--
Author: Gustavo Ferreira Dias
Date: Nov 22, 2026
Purpose: Reproduce and interpret the two-UAV RGB photogrammetry experiment.
-->

# Two-UAV photogrammetry

Two simulated UAVs photograph static objects from overlapping viewpoints. The experiment measures how camera pose information affects sparse 3D reconstruction. The simulator supplies calibrated images and metric reference geometry. All three reconstructions use RGB feature correspondences.

## Method choice

COLMAP's incremental structure-from-motion pipeline with CPU SIFT suits a small, textured scene, a single CPU worker and repeated comparisons using the same features. Its calibrated triangulator accepts externally specified camera poses. Learned feed-forward methods such as VGGT also predict geometry across views. The VGGT authors measured inference on an NVIDIA H100 (supplement, section F, Table B). Its reported runtime therefore does not establish performance on this laptop. This project compares pose information within one reconstruction pipeline. It does not benchmark different reconstruction engines.

- [COLMAP, feature choices and reconstruction with known camera poses](https://colmap.github.io/faq.html#reconstruct-sparse-dense-model-from-known-camera-poses)
- [Schönberger and Frahm, Structure-from-Motion Revisited, sections 4.3–4.4, pp. 4107–4108](https://openaccess.thecvf.com/content_cvpr_2016/papers/Schonberger_Structure-From-Motion_Revisited_CVPR_2016_paper.pdf)
- [Wang et al., VGGT, supplementary material, section F](https://openaccess.thecvf.com/content/CVPR2025/supplemental/Wang_VGGT_Visual_Geometry_CVPR_2025_supplemental.pdf)
- [CoppeliaSim vision sensors and RGB acquisition](https://manual.coppeliarobotics.com/en/visionSensors.htm)

## What the comparison measures

| Mode | Camera information available during reconstruction | Interpretation |
|---|---|---|
| Images only | Intrinsic calibration and RGB correspondences | Camera geometry and scene are recovered up to a global similarity. Metric evaluation requires an external alignment. |
| Exact poses | Intrinsics and the simulator pose of each camera at exposure | Fixed-pose triangulation measures the effect of image matching and viewing geometry with accurate extrinsics. |
| Noisy poses | Intrinsics and reproducibly perturbed camera poses | Fixed-pose triangulation measures sensitivity to the selected perturbation. |

The metric reference comes from the simulated scene. Exact poses model an ideal shared coordinate frame. The perturbation experiment models errors in that frame. Neither run implements an onboard estimator for relative UAV localization. The point clouds contain reconstructed visual features on observed surfaces. They do not constitute a dense or watertight model.

## How to run

Run the commands from this branch's repository root in a graphical desktop session. A native launch uses the current user's permissions. On the tested workstation the launcher detects the CoppeliaSim installation. Other installations can be selected with COPPELIA_ROOT.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-photogrammetry.txt
python3 run_photogrammetry.py
```

Open the included `scenes/photogrammetry.ttt` to inspect the two vehicles and objects. Each capture also saves its own scene as `photogrammetry.ttt` inside the survey directory. The launcher defaults to two UAVs and eight views per UAV as a small CPU experiment. Its configurable vehicle count follows the project’s one-to-six workstation limit. The three object dimensions, arc radius, heights, framing, texture and optical parameters are simulation design conventions defined in `scripts/capture_photogrammetry.py`. The dataset manifest references the RGB images and records their calibration and poses. Distances use meters. Each camera-to-world transform maps camera coordinates (right, down, forward) into the simulator world.

The reconstruction directory contains three colored PLY point clouds, `metrics.json` and `used_poses.json`. The PLYs can be opened in a desktop point cloud viewer. Use the same dataset manifest to compare alternate error settings, and give each reconstruction a new output directory. Finish capture before running reconstruction on a low-memory machine.

## Verified two-drone survey

Two kinematic quadcopters carried perspective RGB sensors along overlapping arcs around three textured blocks of different heights. Each camera recorded eight 640 × 480 images. The reference geometry consists of 16 rectangles (ground plus the exposed faces of the blocks). The reported coverage includes the entire reference area, including regions the cameras could not see.

| Camera poses | Registered images | Sparse points | Median distance to a reference surface | Reference area covered within 10 cm |
|---|---:|---:|---:|---:|
| Images only, similarity-aligned | 16 | 4,194 | 3.24 mm | 72.8% |
| Exact simulator poses | 16 | 4,197 | 2.62 mm | 72.5% |
| Perturbed poses, held fixed | 16 | 2,505 | 214.98 mm | 36.1% |

Each perturbed exposure used a 5 cm translation and a 2° rotation about independently drawn directions (seed 0). These are experimental settings. The image-only cloud was aligned to world meters after reconstruction using alternating registered cameras. The other half were held out for camera error. The fixed-pose clouds used their supplied metric frame directly. Coverage was measured on a 10 cm reference grid. See the per-face metrics for the contribution of the ground and each block face. This is one deterministic, deliberately textured scene and one noise realization.

The launcher uses the native simulator with a graphical display, one reconstruction worker and a fresh survey directory under `results/photogrammetry/`. The 300-second per-stage default is a workstation watchdog. Use `--stage-timeout` to change the budget. The helper allows ten additional seconds for process cleanup. To run the stages individually, choose a fresh capture directory as below. Running only the last command recreates the preview from an existing comparison.

```bash
survey=results/my-survey
.venv/bin/python scripts/capture_photogrammetry.py --native --output-directory "$survey"
.venv/bin/python scripts/reconstruct_photogrammetry.py "$survey/dataset.json" --output "$survey/reconstruction"
.venv/bin/python scripts/preview_photogrammetry.py "$survey/dataset.json" "$survey/reconstruction"
```

The [archived two-drone survey](../results/photogrammetry/survey-3a2cef6t/) contains the 16 source images, calibration, poses, simulator scene and COLMAP models. Open the [comparison figure](../results/photogrammetry/survey-3a2cef6t/reconstruction/preview.png) or inspect the [measured results](../results/photogrammetry/survey-3a2cef6t/reconstruction/metrics.json).
