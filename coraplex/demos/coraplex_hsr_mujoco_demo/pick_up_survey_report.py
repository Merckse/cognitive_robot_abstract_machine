"""
Tables and figures of the results of the pick-up survey of ``demo-pick-up-survey``.

The tables go to the terminal and to ``summary.md``; the figures, next to it, show how
often each object was lifted and why it was not, where the robot stood for each trial,
and how the share of lifted trials changes with every setting the survey varied.
"""

from __future__ import annotations

import statistics
from collections import Counter
from dataclasses import dataclass
from enum import Enum, StrEnum, auto
from pathlib import Path

import numpy as np
from krrood.patterns.classproperty import classproperty
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon, Rectangle as RectanglePatch

from pick_up_survey_trials import (
    PickUpTrial,
    TrialMeasurements,
    TrialResult,
    TrialVerdict,
)

# %% what a figure shows a verdict as


@dataclass(kw_only=True)
class MarkStyle:
    """
    How a figure draws the trials of one outcome.
    """

    label: str
    """
    What the legend calls the outcome.
    """

    color: str
    """
    The fill of the mark, as a hex color.
    """

    marker: str
    """
    The matplotlib marker of the mark, which tells outcomes apart without their color.
    """


class Outcome(Enum):
    """
    The outcomes a figure tells apart, folding the rare verdicts into one, so that no
    more than three hues share a plot.
    """

    LIFTED = auto()
    """
    The object was lifted.
    """

    COLLISION = auto()
    """
    Collision avoidance was violated.
    """

    STALLED = auto()
    """
    A motion stalled.
    """

    NOT_LIFTED = auto()
    """
    The plan succeeded without lifting the object.
    """

    OTHER_FAILURE = auto()
    """
    The plan failed otherwise, or the trial's process crashed or timed out.
    """

    BLOCKED = auto()
    """
    The standing pose was inside the furniture, so the trial did not run.
    """

    @classmethod
    def of_verdict(cls, verdict: TrialVerdict) -> Outcome:
        """
        :return: The outcome a figure shows ``verdict`` as.
        """
        match verdict:
            case TrialVerdict.LIFTED:
                return Outcome.LIFTED
            case TrialVerdict.COLLISION_AVOIDANCE_VIOLATED:
                return Outcome.COLLISION
            case TrialVerdict.STALLED:
                return Outcome.STALLED
            case TrialVerdict.NOT_LIFTED:
                return Outcome.NOT_LIFTED
            case TrialVerdict.STANDING_POSE_BLOCKED:
                return Outcome.BLOCKED
            case _:
                return Outcome.OTHER_FAILURE

    @property
    def style(self) -> MarkStyle:
        """
        How a figure draws this outcome: the status green for lifted, the first two
        categorical hues for the common failures and grays for the rest.
        """
        match self:
            case Outcome.LIFTED:
                return MarkStyle(label="lifted", color="#0aac23", marker="o")
            case Outcome.COLLISION:
                return MarkStyle(
                    label="collision avoidance violated", color="#257de0", marker="s"
                )
            case Outcome.STALLED:
                return MarkStyle(label="motion stalled", color="#f47230", marker="^")
            case Outcome.NOT_LIFTED:
                return MarkStyle(
                    label="not lifted (missed or slipped)", color="#3d3d3d", marker="v"
                )
            case Outcome.OTHER_FAILURE:
                return MarkStyle(label="other failure", color="#8a8a8a", marker="X")
            case Outcome.BLOCKED:
                return MarkStyle(
                    label="standing pose blocked", color="#c8c8c8", marker="o"
                )


class Ink(StrEnum):
    """
    The colors of a figure's text and chrome.
    """

    TEXT = "#191919"
    SECONDARY_TEXT = "#666666"
    GRID = "#e6e6e6"
    SURFACE = "#efefef"
    SURFACE_EDGE = "#c8c8c8"
    OBJECT = "#3d3d3d"
    NEIGHBOR = "#8a8a8a"


# %% the settings a survey varies


class TrialSetting(Enum):
    """
    A setting of a trial that a survey can vary, by which trials are grouped.
    """

    OBJECT = auto()
    OBJECT_SCALE = auto()
    DISTANCE = auto()
    BEARING = auto()
    HEADING_OFFSET = auto()
    GRASP_HEIGHT = auto()
    OBJECT_YAW = auto()
    SURFACE_HEIGHT = auto()
    NEIGHBOR_GAP = auto()

    @property
    def title(self) -> str:
        """
        What a table or an axis calls this setting.
        """
        match self:
            case TrialSetting.OBJECT:
                return "object"
            case TrialSetting.OBJECT_SCALE:
                return "object scale"
            case TrialSetting.DISTANCE:
                return "distance (m)"
            case TrialSetting.BEARING:
                return "bearing (°)"
            case TrialSetting.HEADING_OFFSET:
                return "heading offset (°)"
            case TrialSetting.GRASP_HEIGHT:
                return "grasp height (fraction)"
            case TrialSetting.OBJECT_YAW:
                return "object yaw (°)"
            case TrialSetting.SURFACE_HEIGHT:
                return "counter height (m)"
            case TrialSetting.NEIGHBOR_GAP:
                return "neighbor gap (m)"

    def value_of(self, trial: PickUpTrial) -> str | float:
        """
        :return: The value ``trial`` has for this setting; ``None`` heights read as
            ``"as built"``.
        """
        match self:
            case TrialSetting.OBJECT:
                return trial.object_name
            case TrialSetting.OBJECT_SCALE:
                return trial.object_scale
            case TrialSetting.DISTANCE:
                return trial.standing_pose.distance
            case TrialSetting.BEARING:
                return trial.standing_pose.bearing_degrees
            case TrialSetting.HEADING_OFFSET:
                return trial.standing_pose.heading_offset_degrees
            case TrialSetting.GRASP_HEIGHT:
                return trial.grasp_height_fraction
            case TrialSetting.OBJECT_YAW:
                return trial.object_yaw_degrees
            case TrialSetting.SURFACE_HEIGHT:
                return (
                    "as built" if trial.surface_height is None else trial.surface_height
                )
            case TrialSetting.NEIGHBOR_GAP:
                return trial.neighbor_gap


@dataclass(kw_only=True)
class TrialGroup:
    """
    The trials that share one value of a setting, such as every trial of one object.
    """

    value: str | float
    """
    The value the trials share.
    """

    results: list[TrialResult]
    """
    The results of the trials.
    """

    @property
    def run_results(self) -> list[TrialResult]:
        """
        The results of the trials that ran, which the failure rate counts.
        """
        return [result for result in self.results if result.verdict.was_run]

    @property
    def lifted_count(self) -> int:
        """
        How many trials lifted the object.
        """
        return sum(result.verdict is TrialVerdict.LIFTED for result in self.results)

    @property
    def lifted_share(self) -> float | None:
        """
        The share of the trials that ran which lifted the object, ``None`` if none ran.
        """
        if not self.run_results:
            return None
        return self.lifted_count / len(self.run_results)

    @property
    def most_common_failure(self) -> str:
        """
        The most common reason a trial that ran did not lift the object, empty if all
        of them did.
        """
        reasons = Counter(
            result.reason
            for result in self.run_results
            if result.verdict is not TrialVerdict.LIFTED
        )
        if not reasons:
            return ""
        reason, count = reasons.most_common(1)[0]
        return f"{reason} ({count})"

    @property
    def lifted_measurements(self) -> list[TrialMeasurements]:
        """
        What the end of every trial that lifted the object looked like.
        """
        return [
            result.measurements
            for result in self.results
            if result.verdict is TrialVerdict.LIFTED and result.measurements is not None
        ]

    @property
    def median_grasp_offset(self) -> float | None:
        """
        The median grasp offset of the lifted trials, ``None`` if none lifted.
        """
        offsets = [measured.grasp_offset for measured in self.lifted_measurements]
        return statistics.median(offsets) if offsets else None

    @property
    def median_tilt_degrees(self) -> float | None:
        """
        The median tilt of the object in the lifted trials, ``None`` if none lifted.
        """
        tilts = [measured.object_tilt_degrees for measured in self.lifted_measurements]
        return statistics.median(tilts) if tilts else None


# %% tables


@dataclass(kw_only=True)
class TextTable:
    """
    A table of text, to print or to write as Markdown.
    """

    title: str
    """
    What the table shows.
    """

    headers: list[str]
    """
    The heading of each column.
    """

    rows: list[list[str]]
    """
    The cells of each row.
    """

    def render_plain(self) -> str:
        """
        :return: The table with its columns aligned, for a terminal.
        """
        widths = [
            max(len(cell) for cell in column)
            for column in zip(self.headers, *self.rows)
        ]
        lines = [
            "  ".join(cell.ljust(width) for cell, width in zip(row, widths))
            for row in [self.headers, ["-" * width for width in widths], *self.rows]
        ]
        return "\n".join([self.title, *lines])

    def render_markdown(self) -> str:
        """
        :return: The table in Markdown, under its title as a heading.
        """
        lines = [
            "| " + " | ".join(row) + " |"
            for row in [self.headers, ["---"] * len(self.headers), *self.rows]
        ]
        return "\n".join([f"## {self.title}", "", *lines])


def format_share(share: float | None) -> str:
    """
    :return: ``share`` as a percentage, or a dash if there is none.
    """
    return "–" if share is None else f"{share:.0%}"


def format_length(meters: float | None) -> str:
    """
    :return: ``meters`` in millimeters, or a dash if there is none.
    """
    return "–" if meters is None else f"{meters * 1000:.0f} mm"


# %% the report


@dataclass(kw_only=True)
class SurveyReport:
    """
    The tables and figures of the results of a survey.
    """

    results: list[TrialResult]
    """
    The result of every trial of the survey.
    """

    @classproperty
    def lifted_colormap(cls) -> LinearSegmentedColormap:
        """
        The sequential blue ramp a heat map shades the share of lifted trials with.
        """
        return LinearSegmentedColormap.from_list(
            "lifted", ["#cce3fd", "#84b9f3", "#338ced", "#2370cd", "#0f4a96", "#0e3d7e"]
        )

    def group_by(self, *, setting: TrialSetting) -> list[TrialGroup]:
        """
        :return: The trials grouped by their value of ``setting``, in the order of the
            values.
        """
        groups: dict[str | float, list[TrialResult]] = {}
        for result in self.results:
            groups.setdefault(setting.value_of(result.trial), []).append(result)
        return [
            TrialGroup(value=value, results=groups[value])
            for value in sorted(
                groups, key=lambda value: (isinstance(value, str), value)
            )
        ]

    @property
    def varied_settings(self) -> list[TrialSetting]:
        """
        The settings other than the object that take more than one value in the survey.
        """
        return [
            setting
            for setting in TrialSetting
            if setting is not TrialSetting.OBJECT
            and len(self.group_by(setting=setting)) > 1
        ]

    # %% tables

    def overview_table(self) -> TextTable:
        """
        :return: How many trials there were, ran and lifted the object.
        """
        everything = TrialGroup(value="all", results=self.results)
        return TextTable(
            title="Overview",
            headers=[
                "trials",
                "run",
                "blocked",
                "lifted",
                "lifted share",
                "failure rate",
            ],
            rows=[
                [
                    str(len(self.results)),
                    str(len(everything.run_results)),
                    str(len(self.results) - len(everything.run_results)),
                    str(everything.lifted_count),
                    format_share(everything.lifted_share),
                    format_share(
                        None
                        if everything.lifted_share is None
                        else 1 - everything.lifted_share
                    ),
                ]
            ],
        )

    def object_table(self) -> TextTable:
        """
        :return: For each object, how often it was lifted, its most common failure and
            how well it was held when lifted.
        """
        groups = sorted(
            self.group_by(setting=TrialSetting.OBJECT),
            key=lambda group: (group.lifted_share is None, group.lifted_share or 0.0),
        )
        return TextTable(
            title="By object (lowest lifted share first)",
            headers=[
                "object",
                "run",
                "lifted",
                "lifted share",
                "most common failure",
                "median grasp offset",
                "median tilt",
            ],
            rows=[
                [
                    str(group.value),
                    str(len(group.run_results)),
                    str(group.lifted_count),
                    format_share(group.lifted_share),
                    group.most_common_failure,
                    format_length(group.median_grasp_offset),
                    "–"
                    if group.median_tilt_degrees is None
                    else f"{group.median_tilt_degrees:.0f}°",
                ]
                for group in groups
            ],
        )

    def reason_table(self) -> TextTable:
        """
        :return: Every reason trials failed for, the most common first, with the
            objects it hit and what its failures named most often.
        """
        by_reason: dict[str, list[TrialResult]] = {}
        for result in self.results:
            if result.verdict.was_run and result.verdict is not TrialVerdict.LIFTED:
                by_reason.setdefault(result.reason, []).append(result)
        run_count = len(TrialGroup(value="all", results=self.results).run_results)
        rows = []
        for reason, results in sorted(
            by_reason.items(), key=lambda item: -len(item[1])
        ):
            details = Counter(
                detail for result in results for detail in result.failure_details
            ) or Counter(result.message[:80] for result in results if result.message)
            objects = Counter(result.trial.object_name for result in results)
            rows.append(
                [
                    reason,
                    str(len(results)),
                    format_share(len(results) / run_count),
                    ", ".join(
                        f"{name} ({count})" for name, count in objects.most_common(4)
                    ),
                    "; ".join(
                        f"{detail} ({count})"
                        for detail, count in details.most_common(2)
                    ),
                ]
            )
        return TextTable(
            title="Failure reasons",
            headers=[
                "reason",
                "trials",
                "share of run",
                "objects most hit",
                "most named",
            ],
            rows=rows,
        )

    def setting_table(self, *, setting: TrialSetting) -> TextTable:
        """
        :return: For each value of ``setting``, how often the object was lifted.
        """
        return TextTable(
            title=f"By {setting.title}",
            headers=[
                setting.title,
                "run",
                "blocked",
                "lifted",
                "lifted share",
                "most common failure",
            ],
            rows=[
                [
                    str(group.value),
                    str(len(group.run_results)),
                    str(len(group.results) - len(group.run_results)),
                    str(group.lifted_count),
                    format_share(group.lifted_share),
                    group.most_common_failure,
                ]
                for group in self.group_by(setting=setting)
            ],
        )

    def tables(self) -> list[TextTable]:
        """
        :return: Every table of the report, in the order it presents them.
        """
        return [
            self.overview_table(),
            self.object_table(),
            self.reason_table(),
            *(self.setting_table(setting=setting) for setting in self.varied_settings),
        ]

    # %% figures

    @staticmethod
    def style_axes(axes) -> None:
        """
        Make the chrome of ``axes`` recessive: hairline axes, no top and right spines.
        """
        for side in ["top", "right"]:
            axes.spines[side].set_visible(False)
        for side in ["left", "bottom"]:
            axes.spines[side].set_color(Ink.SURFACE_EDGE)
            axes.spines[side].set_linewidth(0.6)
        axes.tick_params(colors=Ink.SECONDARY_TEXT, labelsize=8, length=2)

    @staticmethod
    def outcome_legend_handles(outcomes: list[Outcome]) -> list[Line2D]:
        """
        :return: A legend entry for each of ``outcomes``.
        """
        return [
            Line2D(
                [],
                [],
                linestyle="",
                marker=outcome.style.marker,
                markersize=7,
                markerfacecolor="none"
                if outcome is Outcome.BLOCKED
                else outcome.style.color,
                markeredgecolor=outcome.style.color
                if outcome is Outcome.BLOCKED
                else "white",
                label=outcome.style.label,
            )
            for outcome in outcomes
        ]

    def draw_outcomes_per_object(self, *, path: Path) -> None:
        """
        Draw, for each object, the share of its run trials ending in each outcome, as a
        stacked bar, the object lifted least often at the top.
        """
        groups = sorted(
            [
                group
                for group in self.group_by(setting=TrialSetting.OBJECT)
                if group.run_results
            ],
            key=lambda group: -(group.lifted_share or 0.0),
        )
        outcomes = [outcome for outcome in Outcome if outcome is not Outcome.BLOCKED]
        figure = Figure(figsize=(9, 1.2 + 0.26 * len(groups)), layout="constrained")
        axes = figure.add_subplot()
        for row, group in enumerate(groups):
            left = 0.0
            counts = Counter(
                Outcome.of_verdict(result.verdict) for result in group.run_results
            )
            for outcome in outcomes:
                share = counts[outcome] / len(group.run_results)
                if share == 0:
                    continue
                axes.barh(
                    row,
                    share,
                    left=left,
                    height=0.72,
                    color=outcome.style.color,
                    edgecolor="white",
                    linewidth=1.5,
                )
                left += share
            axes.text(
                1.01,
                row,
                f"{group.lifted_count}/{len(group.run_results)} lifted",
                va="center",
                fontsize=7,
                color=Ink.SECONDARY_TEXT,
            )
        axes.set_yticks(
            range(len(groups)), [str(group.value) for group in groups], fontsize=7
        )
        axes.set_xlim(0, 1.12)
        axes.set_xticks([0, 0.25, 0.5, 0.75, 1], ["0%", "25%", "50%", "75%", "100%"])
        axes.xaxis.grid(True, color=Ink.GRID, linewidth=0.5)
        axes.set_axisbelow(True)
        self.style_axes(axes)
        axes.set_title(
            "How each object's trials ended (standing poses inside the furniture left out)",
            fontsize=10,
            color=Ink.TEXT,
            loc="left",
        )
        figure.legend(
            handles=self.outcome_legend_handles(outcomes),
            loc="outside upper center",
            ncols=3,
            fontsize=8,
            frameon=False,
        )
        figure.savefig(path, dpi=150)

    def draw_standing_poses(self, *, path: Path, columns: int = 6) -> None:
        """
        Draw, for each object, the counter seen from above with every standing pose:
        its outcome at the base's start, which way the base faced, how the base moved
        and from where the hand approached the object.
        """
        groups = [
            group
            for group in self.group_by(setting=TrialSetting.OBJECT)
            if any(result.scene is not None for result in group.results)
        ]
        rows = max(1, int(np.ceil(len(groups) / columns)))
        figure = Figure(figsize=(2.6 * columns, 2.7 * rows + 0.8), layout="constrained")
        for index, group in enumerate(groups):
            axes = figure.add_subplot(rows, columns, index + 1)
            self.draw_standing_poses_of_object(axes=axes, group=group)
        figure.legend(
            handles=[
                *self.outcome_legend_handles(list(Outcome)),
                Line2D(
                    [],
                    [],
                    color=Ink.SECONDARY_TEXT,
                    linewidth=0.8,
                    label="where the base moved",
                ),
                Line2D(
                    [],
                    [],
                    color=Ink.OBJECT,
                    linewidth=1.2,
                    marker=">",
                    markersize=4,
                    label="hand approach of the grasp",
                ),
            ],
            loc="outside upper center",
            ncols=4,
            fontsize=8,
            frameon=False,
        )
        figure.savefig(path, dpi=130)

    def draw_standing_poses_of_object(self, *, axes, group: TrialGroup) -> None:
        """
        Draw the standing poses of one object's trials on ``axes``, see
        :meth:`draw_standing_poses`.
        """
        scenes = [result.scene for result in group.results if result.scene is not None]
        surface = scenes[0].surface
        axes.add_patch(
            RectanglePatch(
                (surface.min_x, surface.min_y),
                surface.max_x - surface.min_x,
                surface.max_y - surface.min_y,
                facecolor=Ink.SURFACE,
                edgecolor=Ink.SURFACE_EDGE,
                linewidth=0.6,
            )
        )
        axes.add_patch(
            Polygon(
                [(point.x, point.y) for point in scenes[0].object_outline],
                facecolor=Ink.OBJECT,
                edgecolor="none",
            )
        )
        if scenes[0].neighbor_outline:
            axes.add_patch(
                Polygon(
                    [(point.x, point.y) for point in scenes[0].neighbor_outline],
                    facecolor=Ink.NEIGHBOR,
                    edgecolor="none",
                )
            )
        approaches = set()
        for result in group.results:
            scene = result.scene
            if scene is None:
                continue
            style = Outcome.of_verdict(result.verdict).style
            start = scene.base_start
            axes.add_patch(
                Circle(
                    (start.x, start.y),
                    scene.base_radius,
                    fill=False,
                    edgecolor=style.color,
                    linewidth=0.4,
                    alpha=0.35,
                )
            )
            axes.annotate(
                "",
                xy=(
                    start.x + 0.1 * np.cos(start.yaw),
                    start.y + 0.1 * np.sin(start.yaw),
                ),
                xytext=(start.x, start.y),
                arrowprops={
                    "arrowstyle": "-|>",
                    "color": style.color,
                    "linewidth": 0.8,
                    "mutation_scale": 6,
                },
            )
            if scene.base_end is not None:
                axes.plot(
                    [start.x, scene.base_end.x],
                    [start.y, scene.base_end.y],
                    color=Ink.SECONDARY_TEXT,
                    linewidth=0.6,
                )
            blocked = result.verdict is TrialVerdict.STANDING_POSE_BLOCKED
            axes.plot(
                start.x,
                start.y,
                linestyle="",
                marker=style.marker,
                markersize=6,
                markerfacecolor="none" if blocked else style.color,
                markeredgecolor=style.color if blocked else "white",
                markeredgewidth=1.0,
                zorder=4,
            )
            if scene.grasp_point is not None and scene.approach_direction is not None:
                approaches.add(
                    (
                        round(scene.grasp_point.x, 3),
                        round(scene.grasp_point.y, 3),
                        round(scene.approach_direction.x, 2),
                        round(scene.approach_direction.y, 2),
                    )
                )
        for x, y, dx, dy in approaches:
            axes.annotate(
                "",
                xy=(x - 0.03 * dx, y - 0.03 * dy),
                xytext=(x - 0.16 * dx, y - 0.16 * dy),
                arrowprops={
                    "arrowstyle": "-|>",
                    "color": Ink.OBJECT,
                    "linewidth": 1.0,
                    "mutation_scale": 7,
                },
                zorder=5,
            )
        xs = [scene.base_start.x for scene in scenes] + [
            point.x for point in scenes[0].object_outline
        ]
        ys = [scene.base_start.y for scene in scenes] + [
            point.y for point in scenes[0].object_outline
        ]
        margin = 0.3
        axes.set_xlim(min(xs) - margin, max(xs) + 0.15)
        axes.set_ylim(min(ys) - margin, max(ys) + margin)
        axes.set_aspect("equal")
        axes.set_xticks([])
        axes.set_yticks([])
        for spine in axes.spines.values():
            spine.set_visible(False)
        axes.set_title(
            f"{group.value}\n{group.lifted_count}/{len(group.run_results)} lifted",
            fontsize=8,
            color=Ink.TEXT,
        )

    def draw_lifted_heat_map(
        self, *, path: Path, row_setting: TrialSetting, column_setting: TrialSetting
    ) -> None:
        """
        Draw the share of lifted trials for every pair of values of ``row_setting`` and
        ``column_setting``, each cell labeled with how many of its trials ran and
        lifted the object.
        """
        rows = self.group_by(setting=row_setting)
        columns = [group.value for group in self.group_by(setting=column_setting)]
        shares = np.full((len(rows), len(columns)), np.nan)
        figure = Figure(
            figsize=(1.6 + 0.62 * len(columns), 1.4 + 0.24 * len(rows)),
            layout="constrained",
        )
        axes = figure.add_subplot()
        for row, row_group in enumerate(rows):
            for column, value in enumerate(columns):
                cell = TrialGroup(
                    value=value,
                    results=[
                        result
                        for result in row_group.results
                        if column_setting.value_of(result.trial) == value
                    ],
                )
                if cell.lifted_share is None:
                    label = "blocked" if cell.results else ""
                    axes.text(
                        column,
                        row,
                        label,
                        ha="center",
                        va="center",
                        fontsize=6,
                        color=Ink.SECONDARY_TEXT,
                    )
                    continue
                shares[row, column] = cell.lifted_share
                axes.text(
                    column,
                    row,
                    f"{cell.lifted_count}/{len(cell.run_results)}",
                    ha="center",
                    va="center",
                    fontsize=6,
                    color="white" if cell.lifted_share > 0.55 else Ink.TEXT,
                )
        image = axes.imshow(
            shares, cmap=self.lifted_colormap, vmin=0, vmax=1, aspect="auto"
        )
        axes.set_xticks(
            range(len(columns)), [str(value) for value in columns], fontsize=7
        )
        axes.set_yticks(
            range(len(rows)), [str(group.value) for group in rows], fontsize=7
        )
        axes.set_xlabel(column_setting.title, fontsize=8, color=Ink.SECONDARY_TEXT)
        axes.set_ylabel(row_setting.title, fontsize=8, color=Ink.SECONDARY_TEXT)
        self.style_axes(axes)
        colorbar = figure.colorbar(
            image, ax=axes, shrink=0.8, format=lambda value, _: f"{value:.0%}"
        )
        colorbar.ax.tick_params(labelsize=7, colors=Ink.SECONDARY_TEXT)
        colorbar.outline.set_visible(False)
        axes.set_title(
            f"Share of run trials that lifted the object, by {row_setting.title} "
            f"and {column_setting.title}",
            fontsize=9,
            color=Ink.TEXT,
            loc="left",
        )
        figure.savefig(path, dpi=150)

    # %% writing it all

    def write(self, *, folder: Path) -> list[Path]:
        """
        Print the tables, and write them to ``summary.md`` in ``folder`` with the
        figures next to it.

        :return: The files written.
        """
        figures = [folder / "outcomes_per_object.png", folder / "standing_poses.png"]
        self.draw_outcomes_per_object(path=figures[0])
        self.draw_standing_poses(path=figures[1])
        if {TrialSetting.DISTANCE, TrialSetting.BEARING} <= set(self.varied_settings):
            figures.append(folder / "lifted_by_distance_and_bearing.png")
            self.draw_lifted_heat_map(
                path=figures[-1],
                row_setting=TrialSetting.DISTANCE,
                column_setting=TrialSetting.BEARING,
            )
        for setting in self.varied_settings:
            figures.append(folder / f"lifted_by_object_and_{setting.name.lower()}.png")
            self.draw_lifted_heat_map(
                path=figures[-1],
                row_setting=TrialSetting.OBJECT,
                column_setting=setting,
            )
        tables = self.tables()
        for table in tables:
            print(f"\n{table.render_plain()}")
        summary = folder / "summary.md"
        summary.write_text(
            "\n\n".join(
                [
                    "# Pick-up survey",
                    *(table.render_markdown() for table in tables),
                    *(f"![{figure.stem}]({figure.name})" for figure in figures),
                ]
            )
            + "\n"
        )
        print(f"\nReport written to {summary}")
        return [summary, *figures]
