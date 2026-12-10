"""
Tests for the survey of the HSR picking objects up from the counter from many standing
poses, and for its report.
"""

from __future__ import annotations

import importlib
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from .test_hsr_mujoco_lab_demo import DEMO_FOLDER

# %% the scripts, loaded from their folder


@pytest.fixture(scope="module")
def survey() -> ModuleType:
    """
    The ``demo-pick-up-survey`` script, which imports its neighbours by name.
    """
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(DEMO_FOLDER))
        return importlib.import_module("demo-pick-up-survey")


@pytest.fixture(scope="module")
def trials(survey: ModuleType) -> ModuleType:
    """
    The ``pick_up_survey_trials`` module the survey records its trials with.
    """
    return importlib.import_module("pick_up_survey_trials")


@pytest.fixture
def milk_trial(trials: ModuleType):
    """
    A trial picking the milk up from straight before it.
    """
    return trials.PickUpTrial(
        index=3,
        object_name="MILK",
        object_scale=1.0,
        standing_pose=trials.StandingPose(
            distance=0.5, bearing_degrees=0.0, heading_offset_degrees=0.0
        ),
        grasp_height_fraction=0.5,
        object_yaw_degrees=0.0,
        surface_height=None,
        neighbor_name=None,
        neighbor_gap=0.05,
    )


# %% where the robot stands


def test_a_standing_pose_straight_before_the_object_faces_it(trials: ModuleType):
    pose = trials.StandingPose(
        distance=0.5, bearing_degrees=0.0, heading_offset_degrees=0.0
    ).compute_base_pose(
        object_position=trials.PlanarPoint(x=0.85, y=0.0), outward_direction=np.pi
    )

    assert [pose.x, pose.y, pose.yaw] == pytest.approx([0.35, 0.0, 0.0])


def test_a_bearing_swings_the_base_around_the_object_still_facing_it(
    trials: ModuleType,
):
    pose = trials.StandingPose(
        distance=0.5, bearing_degrees=90.0, heading_offset_degrees=0.0
    ).compute_base_pose(
        object_position=trials.PlanarPoint(x=0.85, y=0.0), outward_direction=np.pi
    )

    assert [pose.x, pose.y, pose.yaw] == pytest.approx([0.85, -0.5, np.pi / 2])


def test_a_heading_offset_turns_the_base_away_from_the_object(trials: ModuleType):
    pose = trials.StandingPose(
        distance=0.5, bearing_degrees=0.0, heading_offset_degrees=30.0
    ).compute_base_pose(
        object_position=trials.PlanarPoint(x=0.85, y=0.0), outward_direction=np.pi
    )

    assert pose.yaw == pytest.approx(np.radians(30.0))


# %% the trials of a survey


def test_the_grid_makes_a_trial_for_every_combination(survey: ModuleType):
    grid = survey.SurveyGrid(
        distances=[0.4, 0.5],
        bearings_degrees=[-10.0, 0.0, 10.0],
        object_scales=[1.0, 2.0],
    )

    created = grid.create_trials(object_names=["MILK", "CUP"])

    assert len(created) == 2 * 2 * 3 * 2
    assert [trial.index for trial in created] == list(range(len(created)))


def test_the_neighbor_is_never_the_object_picked_up(survey: ModuleType):
    grid = survey.SurveyGrid(
        distances=[0.5], bearings_degrees=[0.0], neighbor_name="CUP"
    )

    created = grid.create_trials(object_names=["MILK", "CUP"])

    assert [trial.object_name for trial in created] == ["MILK"]


def test_a_trial_result_reads_back_as_it_was_saved(
    trials: ModuleType, milk_trial, tmp_path: Path
):
    result = trials.TrialResult(
        trial=milk_trial,
        verdict=trials.TrialVerdict.COLLISION_AVOIDANCE_VIOLATED,
        failed_step="PickUpAction › ReachAction",
        failure_details=["counter ↔ hsrb/hand_palm_link"],
    )

    result.save(path=tmp_path / "result.json")

    assert trials.TrialResult.from_file(path=tmp_path / "result.json") == result


def test_a_blocked_trial_does_not_count_as_run(trials: ModuleType):
    assert not trials.TrialVerdict.STANDING_POSE_BLOCKED.was_run


def test_a_crash_is_named_by_the_class_of_its_exception(trials: ModuleType, milk_trial):
    result = trials.TrialResult(
        trial=milk_trial,
        verdict=trials.TrialVerdict.CRASHED,
        message="coraplex.exceptions.WidthBeyondGripperOpening: opens only 0.137 m",
    )

    assert result.reason == f"{trials.TrialVerdict.CRASHED}: WidthBeyondGripperOpening"


# %% the objects


def test_a_y_up_mesh_is_turned_to_stand_on_the_world_z_axis(survey: ModuleType):
    turned = survey.pick_up_objects.MeshUpAxis.Y.turn_upright().to_np()

    assert list(turned[:3, :3] @ np.array([0.0, 1.0, 0.0])) == pytest.approx(
        [0.0, 0.0, 1.0]
    )


def test_a_scaled_object_is_spawned_scaled(survey: ModuleType):
    milk = survey.pick_up_objects.PickUpObject.from_mesh_name("MILK")
    scene = survey.pick_up_objects.ObjectPickUpDemonstration().scene_specification()
    heights = []
    for scale in [1.0, 2.0]:
        world = scene.create_world()
        graspable = survey.replace(milk, scale=scale).spawn(world=world)
        box = graspable.root.collision.as_bounding_box_collection_in_frame(
            graspable.root
        ).bounding_box()
        heights.append(float(box.max_z - box.min_z))

    assert heights[1] == pytest.approx(2 * heights[0])


def test_the_catalogue_annotates_every_mesh_of_a_folder(
    survey: ModuleType, tmp_path: Path
):
    milk_mesh = survey.pick_up_objects.ObjectMesh.MILK
    (tmp_path / "milk_carton.stl").write_bytes(Path(milk_mesh).read_bytes())

    catalogue = survey.ObjectCatalogue.from_mesh_folder(
        folder=tmp_path, up_axis=survey.pick_up_objects.MeshUpAxis.Y
    )

    library_object = catalogue.objects["milk_carton"]
    assert library_object.semantic_annotation_type.__name__ == "Milk"
    assert library_object.up_axis is survey.pick_up_objects.MeshUpAxis.Y


# %% the report


def test_the_report_writes_its_summary_and_every_figure(
    survey: ModuleType, trials: ModuleType, milk_trial, tmp_path: Path
):
    from dataclasses import replace

    scene = trials.TrialScene(
        surface=trials.Rectangle(min_x=0.7, max_x=1.3, min_y=-0.5, max_y=0.5),
        object_outline=[
            trials.PlanarPoint(x=x, y=y)
            for x, y in [(0.82, -0.03), (0.88, -0.03), (0.88, 0.03), (0.82, 0.03)]
        ],
        neighbor_outline=[],
        base_start=trials.PlanarPose(x=0.35, y=0.0, yaw=0.0),
        base_end=trials.PlanarPose(x=0.3, y=0.0, yaw=0.0),
        base_radius=0.22,
        grasp_point=trials.PlanarPoint(x=0.85, y=0.0),
        approach_direction=trials.PlanarPoint(x=1.0, y=0.0),
    )
    results = [
        trials.TrialResult(
            trial=replace(
                milk_trial,
                index=index,
                standing_pose=trials.StandingPose(
                    distance=distance,
                    bearing_degrees=bearing,
                    heading_offset_degrees=0.0,
                ),
            ),
            verdict=verdict,
            scene=scene,
        )
        for index, (distance, bearing, verdict) in enumerate(
            [
                (0.5, 0.0, trials.TrialVerdict.LIFTED),
                (0.5, 20.0, trials.TrialVerdict.STALLED),
                (0.6, 0.0, trials.TrialVerdict.COLLISION_AVOIDANCE_VIOLATED),
                (0.6, 20.0, trials.TrialVerdict.STANDING_POSE_BLOCKED),
            ]
        )
    ]

    written = survey.SurveyReport(results=results).write(folder=tmp_path)

    assert sorted(path.name for path in written) == sorted(
        [
            "summary.md",
            "outcomes_per_object.png",
            "standing_poses.png",
            "lifted_by_distance_and_bearing.png",
            "lifted_by_object_and_distance.png",
            "lifted_by_object_and_bearing.png",
        ]
    )
    assert all(path.stat().st_size > 0 for path in written)
