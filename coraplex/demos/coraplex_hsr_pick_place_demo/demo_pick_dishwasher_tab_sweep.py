"""
Tries the pick-up of :mod:`demo_pick_dishwasher_tab_raw` in simulation with the tab at
several distances from the robot and turned several ways, and shows the success of
each combination as a matrix.

Run it from this folder::

    python demo_pick_dishwasher_tab_sweep.py

Every trial is a process of its own, so a trial that fails ends only itself.
"""

# ruff: noqa: E402
from __future__ import annotations

# %% finding the modules of this folder and of the suturo challenge

import sys
from pathlib import Path

# Started from anywhere or imported by Giskard, the demos import each other and the
# shared modules of the suturo challenge, such as hsr_gripper, by their bare names.
sys.path[:0] = [
    folder
    for folder in map(
        str,
        [
            Path(__file__).resolve().parent,
            Path(__file__).resolve().parents[1] / "suturo_pick_and_place_challenge",
        ],
    )
    if folder not in sys.path
]

# %% imports

import argparse
import csv
import subprocess
from dataclasses import dataclass, field
from enum import IntEnum, StrEnum

import matplotlib
import numpy as np

from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.world_entity import Body

from demo_pick_dishwasher_tab_raw import DishwasherTabRawDemonstration, RawDemoBody

matplotlib.use("Agg")

from matplotlib import pyplot  # noqa: E402

# %% the outcome of a trial


class TrialOutcome(IntEnum):
    """
    How a trial ended; the value is the exit status of its process.
    """

    HELD = 0
    """
    The robot still holds the tab, lifted off the table, when the plan ends.
    """

    NOT_HELD = 3
    """
    The plan ran to its end, but the tab is not in the hand.
    """

    ABORTED = 1
    """
    The plan did not run to its end.
    """

    TIMED_OUT = 124
    """
    The trial took longer than it was given.
    """


class ResultFile(StrEnum):
    """
    The files a sweep writes.
    """

    TRIALS = "trials.csv"
    MATRIX = "success_matrix.png"


@dataclass(kw_only=True)
class Trial:
    """
    One attempt to pick up the tab.
    """

    distance: float
    """
    How far the robot's base starts from the tab, in meters.
    """

    orientation: float
    """
    How far the tab is turned against the robot's heading, in degrees.
    """

    repetition: int
    """
    Which of the attempts at this distance and orientation this is, from zero.
    """

    outcome: TrialOutcome
    """
    How the attempt ended.
    """

    failure: str = ""
    """
    The last line the process of an aborted attempt wrote to its error stream.
    """


# %% one trial


@dataclass(kw_only=True)
class DishwasherTabPlacementDemonstration(DishwasherTabRawDemonstration):
    """
    The pick-up of :class:`DishwasherTabRawDemonstration` with the robot starting a
    chosen distance from the tab, facing it, and the tab turned a chosen way.
    """

    tab_distance: float
    """
    How far the robot's base starts from the tab, in meters.
    """

    tab_orientation: float
    """
    How far the tab is turned against the robot's heading, in radians.
    """

    held_distance: float = 0.05
    """
    How far the tab may be from the tool frame to count as held, in meters.
    """

    lifted_height: float = 0.05
    """
    How far above the table the tab has to be to count as lifted, in meters.
    """

    def build_simulated_world(self) -> World:
        """
        Build the scene and put the robot :attr:`tab_distance` west of the table corner
        the tab will lie in, facing east.
        """
        world = self.build_scene()
        table_box = self._find_table(world=world).collision
        table_box = table_box.as_bounding_box_collection_in_frame(
            world.root
        ).bounding_box()
        self.robot_start = HomogeneousTransformationMatrix.from_xyz_rpy(
            x=table_box.min_x + self.corner_inset - self.tab_distance,
            y=table_box.max_y - self.corner_inset,
        )
        self.robot_specification().spawn(world)
        return world

    def compute_corner_pose(self, *, table: Body, tab: DishwasherTab) -> Pose:
        """
        Differs from :meth:`DishwasherTabRawDemonstration.compute_corner_pose` in
        turning the tab :attr:`tab_orientation` against the world's x-axis.
        """
        world = table._world
        corner = world.transform(
            super().compute_corner_pose(table=table, tab=tab), world.root
        ).position.to_np()
        return world.transform(
            Pose.from_xyz_rpy(
                x=float(corner[0]),
                y=float(corner[1]),
                z=float(corner[2]),
                yaw=self.tab_orientation,
                reference_frame=world.root,
            ),
            table,
        )

    def judge(self, *, world: World) -> TrialOutcome:
        """
        :param world: The world after the plan ran.
        :return: Whether the robot holds the tab off the table.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        tab = world.get_body_by_name(RawDemoBody.DISHWASHER_TAB.value)
        table_top = (
            self._find_table(world=world)
            .collision.as_bounding_box_collection_in_frame(world.root)
            .bounding_box()
            .max_z
        )
        tab_position = tab.global_pose.position.to_np()[:3]
        tool_position = arm.end_effector.tool_frame.global_pose.position.to_np()[:3]
        if tab_position[2] - table_top < self.lifted_height:
            return TrialOutcome.NOT_HELD
        if np.linalg.norm(tab_position - tool_position) > self.held_distance:
            return TrialOutcome.NOT_HELD
        return TrialOutcome.HELD

    def _find_table(self, *, world: World) -> Body:
        return world.get_semantic_annotation_by_name(
            RawDemoBody.COFFEE_TABLE.value
        ).root


def run_trial(*, distance: float, orientation: float) -> TrialOutcome:
    """
    :param distance: How far the robot's base starts from the tab, in meters.
    :param orientation: How far the tab is turned against the robot, in degrees.
    :return: How the pick-up in this process ended.
    """
    demonstration = DishwasherTabPlacementDemonstration(
        tab_distance=distance,
        tab_orientation=float(np.radians(orientation)),
        headless=True,
    )
    return demonstration.judge(world=demonstration.run())


# %% the sweep


@dataclass(kw_only=True)
class PlacementSweep:
    """
    Trials of every combination of :attr:`distances` and :attr:`orientations`.
    """

    distances: list[float] = field(default_factory=lambda: [0.4, 0.55, 0.7, 0.85, 1.0])
    """
    How far the robot's base starts from the tab, in meters.
    """

    orientations: list[float] = field(default_factory=lambda: [0.0, 45.0, 90.0, 135.0])
    """
    How far the tab is turned against the robot, in degrees; the tab looks the same
    after half a turn.
    """

    repetitions: int = 1
    """
    How often each combination is tried.
    """

    seconds_per_trial: int = 400
    """
    How long a trial may take before it is stopped.
    """

    output_directory: Path = field(
        default_factory=lambda: Path(__file__).resolve().parent / "sweep_results"
    )
    """
    Where the trials and the matrix are written.
    """

    def run(self) -> list[Trial]:
        """
        Run every trial one after the other and write the results after each, so an
        interrupted sweep keeps what it has.

        :return: The trials.
        """
        self.output_directory.mkdir(parents=True, exist_ok=True)
        trials = []
        for repetition in range(self.repetitions):
            for distance in self.distances:
                for orientation in self.orientations:
                    trial = self._run_in_own_process(
                        distance=distance,
                        orientation=orientation,
                        repetition=repetition,
                    )
                    trials.append(trial)
                    print(
                        f"distance {distance} m, orientation {orientation} deg: "
                        f"{trial.outcome.name} {trial.failure}",
                        flush=True,
                    )
                    self.write_trials(trials=trials)
        self.draw_matrix(trials=trials)
        return trials

    def _run_in_own_process(
        self, *, distance: float, orientation: float, repetition: int
    ) -> Trial:
        completed = subprocess.run(
            [
                "timeout",
                str(self.seconds_per_trial),
                sys.executable,
                str(Path(__file__).resolve()),
                "--distance",
                str(distance),
                "--orientation",
                str(orientation),
            ],
            cwd=Path(__file__).resolve().parent,
            capture_output=True,
            text=True,
        )
        outcome = TrialOutcome(completed.returncode)
        error_lines = completed.stderr.strip().splitlines()
        failure = ""
        if outcome == TrialOutcome.ABORTED and error_lines:
            errors = [
                line for line in error_lines if "Error:" in line or "failures." in line
            ]
            failure = (errors or error_lines)[-1]
        return Trial(
            distance=distance,
            orientation=orientation,
            repetition=repetition,
            outcome=outcome,
            failure=failure,
        )

    def write_trials(self, *, trials: list[Trial]) -> None:
        """
        :param trials: The trials written to :attr:`ResultFile.TRIALS`.
        """
        with open(self.output_directory / ResultFile.TRIALS, "w") as file:
            writer = csv.writer(file)
            writer.writerow(
                ["distance", "orientation", "repetition", "outcome", "failure"]
            )
            for trial in trials:
                writer.writerow(
                    [
                        trial.distance,
                        trial.orientation,
                        trial.repetition,
                        trial.outcome.name,
                        trial.failure,
                    ]
                )

    def compute_success_matrix(self, *, trials: list[Trial]) -> np.ndarray:
        """
        :param trials: At least one trial of every combination.
        :return: The share of held trials, a row per distance and a column per
            orientation.
        """
        return np.array(
            [
                [
                    np.mean(
                        [
                            trial.outcome == TrialOutcome.HELD
                            for trial in trials
                            if trial.distance == distance
                            and trial.orientation == orientation
                        ]
                    )
                    for orientation in self.orientations
                ]
                for distance in self.distances
            ]
        )

    def draw_matrix(self, *, trials: list[Trial]) -> None:
        """
        Print the success matrix and draw it into :attr:`ResultFile.MATRIX`.

        :param trials: At least one trial of every combination.
        """
        matrix = self.compute_success_matrix(trials=trials)
        print(
            "distance \\ orientation " + " ".join(f"{o:>6}" for o in self.orientations)
        )
        for distance, row in zip(self.distances, matrix):
            print(f"{distance:>22} " + " ".join(f"{share:>6.0%}" for share in row))
        figure, axes = pyplot.subplots(figsize=(7, 5))
        image = axes.imshow(matrix, vmin=0, vmax=1, cmap="RdYlGn")
        axes.set_xticks(range(len(self.orientations)), self.orientations)
        axes.set_yticks(range(len(self.distances)), self.distances)
        axes.set_xlabel("tab orientation against the robot (degrees)")
        axes.set_ylabel("start distance to the tab (m)")
        axes.set_title(f"share of successful pick-ups, {self.repetitions} per cell")
        for (row, column), share in np.ndenumerate(matrix):
            axes.text(column, row, f"{share:.0%}", ha="center", va="center")
        figure.colorbar(image)
        figure.savefig(self.output_directory / ResultFile.MATRIX, dpi=150)
        pyplot.close(figure)


# %% running the sweep


def main() -> None:
    """
    Run one trial if a distance and an orientation are given, the whole sweep otherwise.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance", type=float)
    parser.add_argument("--orientation", type=float)
    parser.add_argument("--repetitions", type=int, default=1)
    parser.add_argument("--output", type=Path)
    arguments = parser.parse_args()
    if arguments.distance is not None and arguments.orientation is not None:
        sys.exit(
            run_trial(distance=arguments.distance, orientation=arguments.orientation)
        )
    sweep = PlacementSweep(repetitions=arguments.repetitions)
    if arguments.output is not None:
        sweep.output_directory = arguments.output
    sweep.run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_dishwasher_tab_sweep

    demo_pick_dishwasher_tab_sweep.main()
