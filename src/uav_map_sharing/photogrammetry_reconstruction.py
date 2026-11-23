"""photogrammetry_reconstruction.py: build sparse models from shared photo matches.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pycolmap
from scipy.spatial.transform import Rotation

from .photogrammetry_metrics import fit_similarity, pose_metrics, surface_metrics


def matched_database(root, camera, names, output, threads, seed):
    """Extract and geometrically verify photo correspondences once on CPU.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Reuse a complete database only when its inputs and settings match.
    @param root - dataset directory containing the relative image paths
    @param camera - shared COLMAP PINHOLE calibration
    @param names - relative image filenames
    @param output - directory for the database
    @param threads - CPU worker limit
    @param seed - geometric verification random seed
    @return database path
    """
    digest = sha256(json.dumps(
        [camera, names, threads, seed, pycolmap.__version__], sort_keys=True
    ).encode())
    for name in names:
        digest.update(sha256((root / name).read_bytes()).digest())
    target = output / f"matches-{digest.hexdigest()}.db"
    if target.is_file():
        return target
    with TemporaryDirectory(dir=output) as workspace:
        database = Path(workspace) / "matches.db"
        reader = pycolmap.ImageReaderOptions(
            camera_model=camera["model"],
            camera_params=",".join(map(str, camera["params"])),
        )
        pycolmap.extract_features(
            database, root, image_names=names, camera_mode=pycolmap.CameraMode.SINGLE,
            reader_options=reader, device=pycolmap.Device.cpu,
            extraction_options=pycolmap.FeatureExtractionOptions(num_threads=threads),
        )
        verification = pycolmap.TwoViewGeometryOptions()
        verification.ransac.random_seed = seed
        pycolmap.match_exhaustive(
            database, device=pycolmap.Device.cpu, verification_options=verification,
            matching_options=pycolmap.FeatureMatchingOptions(num_threads=threads),
        )
        database.replace(target)
    return target


def perturbed_poses(reference, translation_m, rotation_deg, seed):
    """Add controlled independent position and orientation errors per frame.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Draw isotropic world translation directions and local rotation axes.
    @param reference - true camera-to-world transforms indexed by filename
    @param translation_m - fixed center displacement magnitude in meters
    @param rotation_deg - fixed angle of rotation in degrees
    @param seed - seed used to draw directions for each sorted filename
    @return perturbed camera-to-world transforms
    """
    rng = np.random.default_rng(seed)
    poses = {}
    for name in sorted(reference):
        pose = reference[name].copy()
        directions = rng.normal(size=(2, 3))
        directions /= np.linalg.norm(directions, axis=1)[:, None]
        pose[:3, 3] += translation_m * directions[0]
        offset = Rotation.from_rotvec(np.deg2rad(rotation_deg) * directions[1])
        pose[:3, :3] = pose[:3, :3] @ offset.as_matrix()
        poses[name] = pose
    return poses


def camera_poses(model):
    """Read registered COLMAP poses as camera-to-world transforms.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Convert COLMAP world-to-camera poses to dataset coordinates.
    @param model - a reconstructed sparse model
    @return mapping from registered photo names to homogeneous transforms
    """
    poses = {}
    for identifier in model.reg_image_ids():
        image = model.image(identifier)
        pose = np.eye(4)
        pose[:3] = image.cam_from_world().inverse().matrix()
        poses[image.name] = pose
    return poses


def fixed_model(database, root, poses, output, options):
    """Triangulate photo matches while holding the supplied camera poses fixed.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Keep database image and camera identifiers when building pose models.
    @param database - shared feature and match database
    @param root - directory containing photos
    @param poses - input world poses indexed by relative filename
    @param output - clean directory for the COLMAP triangulator
    @param options - fixed-intrinsics mapper options
    @return triangulated reconstruction
    """
    reference = pycolmap.Reconstruction()
    with pycolmap.Database.open(database) as store:
        for camera in store.read_all_cameras():
            reference.add_camera_with_trivial_rig(camera)
        for image in store.read_all_images():
            transform = pycolmap.Rigid3d(np.linalg.inv(poses[image.name])[:3])
            reference.add_image_with_trivial_frame(image, transform)
    options.fix_existing_frames = True
    model = pycolmap.triangulate_points(
        reference, database, root, output, options=options, refine_intrinsics=False,
    )
    actual = camera_poses(model)
    if actual.keys() != poses.keys() or any(
        not np.allclose(actual[n], poses[n], rtol=0, atol=np.sqrt(np.finfo(float).eps))
        for n in poses
    ):
        raise RuntimeError("triangulation changed the supplied camera poses")
    return model


def evaluate_models(dataset_path, output, translation, angle, seed, threads,
                    spacing, tolerance):
    """Run three sparse reconstructions with the same calibration and matches.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Export colored metric clouds, camera poses and independent surface metrics.
    @param dataset_path - JSON manifest with frames, camera and reference rectangles
    @param output - destination directory for reconstructions and measurements
    @param translation - world position perturbation magnitude in meters
    @param angle - orientation perturbation magnitude in degrees
    @param seed - random seed for noise, mapper and match verification
    @param threads - maximum CPU worker count
    @param spacing - reference surface sampling spacing in meters
    @param tolerance - reference surface coverage tolerance in meters
    @return per-branch comparison results and experimental settings
    """
    if (not np.isfinite([translation, angle, spacing, tolerance]).all()
            or translation < 0 or not 0 <= angle <= 180
            or min(spacing, tolerance) <= 0 or threads < 1 or seed < 0):
        raise ValueError("invalid perturbation, surface, seed or worker settings")
    root = dataset_path.parent
    dataset = json.loads(dataset_path.read_text())
    names = sorted(frame["image"] for frame in dataset["frames"])
    if len(set(names)) != len(names) or any(
        not (root / name).resolve().is_relative_to(root.resolve()) for name in names
    ):
        raise ValueError("dataset requires unique relative image paths")
    camera = dataset["camera"]
    if camera["model"] != "PINHOLE" or len(camera["params"]) != 4:
        raise ValueError("a calibrated PINHOLE camera with fx, fy, cx, cy is required")
    output.mkdir(parents=True, exist_ok=True)
    if (output / "metrics.json").exists():
        raise FileExistsError(f"a completed comparison already exists in {output}")
    database = matched_database(root, camera, names, output, threads, seed)
    options = pycolmap.IncrementalPipelineOptions(
        num_threads=threads, random_seed=seed, ba_use_gpu=False,
        ba_refine_focal_length=False, ba_refine_principal_point=False,
        ba_refine_extra_params=False, ba_refine_sensor_from_rig=False,
    )
    options.mapper.abs_pose_refine_focal_length = False
    options.mapper.abs_pose_refine_extra_params = False
    with TemporaryDirectory(dir=output) as workspace:
        models = pycolmap.incremental_mapping(database, root, workspace, options)
    if not models:
        raise RuntimeError("images-only mapping could not register a reconstruction")
    image_model = max(models.values(), key=lambda model: (
        model.num_reg_images(), model.num_points3D()
    ))
    reference = {frame["image"]: np.asarray(frame["camera_to_world"], dtype=float)
                 for frame in dataset["frames"]}
    noisy = perturbed_poses(reference, translation, angle, seed)
    reconstructed = camera_poses(image_model)
    registered = sorted(reconstructed)
    controls, holdout = registered[::2], registered[1::2]
    if len(controls) < 3 or len(holdout) < 2:
        raise RuntimeError("alignment needs three control and two holdout cameras")
    scale, rotation, offset = fit_similarity(
        [reconstructed[n][:3, 3] for n in controls],
        [reference[n][:3, 3] for n in controls],
    )
    image_model.transform(pycolmap.Sim3d(scale, pycolmap.Rotation3d(rotation), offset))
    results = {
        "dataset": str(dataset_path), "pycolmap_version": pycolmap.__version__,
        "input_images": len(names), "threads": threads, "seed": seed,
        "translation_error_m": translation, "rotation_error_deg": angle,
        "surface_spacing_m": spacing, "surface_tolerance_m": tolerance,
        "alignment": {"control_images": controls, "holdout_images": holdout,
                      "meters_per_sfm_unit": scale, "rotation": rotation.tolist(),
                      "translation_m": offset.tolist()},
        "database": database.name, "models": {},
    }
    used_poses = {}
    for label, supplied in (("images_only", None), ("exact_poses", reference),
                            ("noisy_poses", noisy)):
        if supplied is None:
            model = image_model
        else:
            with TemporaryDirectory(dir=output) as workspace:
                model = fixed_model(database, root, supplied, workspace, options)
        if not model.num_points3D():
            raise RuntimeError(f"{label} produced an empty point cloud")
        model.update_point_3d_errors()
        model.extract_colors_for_all_images(root)
        model_path = output / label
        model_path.mkdir(exist_ok=True)
        model.write(model_path)
        model.export_PLY(output / f"{label}.ply")
        points = np.array([point.xyz for point in model.points3D.values()])
        poses = camera_poses(model)
        used_poses[label] = {name: pose.tolist() for name, pose in poses.items()}
        results["models"][label] = {
            "registered_images": model.num_reg_images(),
            "points": len(points),
            "observations": model.compute_num_observations(),
            "mean_track_length": model.compute_mean_track_length(),
            "mean_reprojection_error_px": model.compute_mean_reprojection_error(),
            "camera_metrics": pose_metrics(poses, reference, holdout),
            "surface_metrics": surface_metrics(points, dataset["surfaces"],
                                               spacing, tolerance),
        }
    (output / "used_poses.json").write_text(json.dumps(used_poses, indent=2))
    (output / "metrics.json").write_text(json.dumps(results, indent=2, allow_nan=False))
    return results
