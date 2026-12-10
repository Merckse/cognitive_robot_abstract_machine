"""Builds one thorough PDF report over every pick-up survey result folder."""

from __future__ import annotations

import json
import re
import sys
import textwrap
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.ticker
import numpy as np
import pandas as pd
import trimesh
from matplotlib.backends.backend_pdf import PdfPages

ROOT = Path(sys.argv[1])
OUTPUT = Path(sys.argv[2])
LIBRARY = Path.home() / "libs" / "STL"
BUILT_IN = ROOT / "coraplex" / "resources" / "objects"
BUILT_IN_FILES = {
    "BIG_KNIFE": "big-knife.stl",
    "BOWL": "bowl.stl",
    "BREAD": "bread.stl",
    "BREAKFAST_CEREAL": "breakfast_cereal.stl",
    "CUP": "jeroen_cup.stl",
    "MILK": "milk.stl",
    "SPOON": "spoon.stl",
    "COKE_BOTTLE": "Static_CokeBottle.stl",
    "MILK_PITCHER": "Static_MilkPitcher.stl",
    "WHISK": "whisk.stl",
    "DISHWASHER_TAB": "dishwasher_tab.stl",
}

# (folder, short label, one-line description, command-line settings)
SURVEYS = [
    ("pick-up-survey-sample-2341", "S sample", "Quick sample: cereal and dishwasher tab, side grasp at half height",
     "BREAKFAST_CEREAL DISHWASHER_TAB --bearings 0 (6 trials)"),
    ("dishwasher-tab-search", "T tab search", "Evening search on the dishwasher tab, side and top grasp (stopped by hand)",
     "DISHWASHER_TAB --grasp-directions top side --grasp-heights 0.3 0.5 0.8 --object-yaws 0 45 90 --distances 0.4 ... --until-lifted"),
    ("pick-up-survey-20261207-2320", "A side h0.5", "Main survey: all objects, side grasp at 0.5 of object height, object not turned",
     "--mesh-folder ~/libs/STL --mesh-up-axis Y --workers 4 (defaults: distances 0.45/0.55/0.65, bearings -45..45 in 15 deg steps)"),
    ("pick-up-survey-night/1-dishwasher-tab-top", "N1 tab top", "Night 1: dishwasher tab, top grasp, grasp heights 0.6-1.5, yaw 0/90",
     "DISHWASHER_TAB --grasp-directions top --grasp-heights 0.6 0.8 1.0 1.15 1.3 1.5 --object-yaws 0 90 --distances 0.45 0.55 0.65 --bearings -15 0 15"),
    ("pick-up-survey-night/2-all-objects-top", "N2 top", "Night 2: all objects, top grasp at the object's top (1.0), yaw 0/90",
     "--grasp-directions top --grasp-heights 1.0 --object-yaws 0 90 --distances 0.45 0.55 0.65 --bearings -15 0 15"),
    ("pick-up-survey-night/3-all-objects-side-turned", "N3 side yaw90", "Night 3: all objects, side grasp at 0.5, object turned 90 deg",
     "--grasp-directions side --object-yaws 90 (other settings as A)"),
    ("pick-up-survey-night/4-all-objects-side-heights", "N4 side h0.3/0.7", "Night 4: all objects, side grasp at 0.3 and 0.7 of object height",
     "--grasp-directions side --grasp-heights 0.3 0.7 (other settings as A)"),
]

CATEGORY_COLORS = {
    "lifted": "#2e7d32",
    "not lifted (slipped)": "#f9a825",
    "stalled while reaching": "#c62828",
    "stalled while grasping": "#ef6c00",
    "too wide for gripper": "#6a1b9a",
    "no grasp geometry": "#455a64",
    "other crash": "#000000",
    "standing pose blocked": "#bdbdbd",
}
CATEGORY_ORDER = list(CATEGORY_COLORS)
PAGE_PORTRAIT = (8.27, 11.69)
PAGE_LANDSCAPE = (11.69, 8.27)
ALL_OBJECT_SURVEYS = ["A side h0.5", "N3 side yaw90", "N4 side h0.3/0.7", "N2 top"]


# %% loading


def categorize(row: dict) -> str:
    verdict = row["verdict"]["name"]
    message = row["message"] or ""
    if verdict == "LIFTED":
        return "lifted"
    if verdict == "NOT_LIFTED":
        return "not lifted (slipped)"
    if verdict == "STANDING_POSE_BLOCKED":
        return "standing pose blocked"
    if verdict == "STALLED":
        return "stalled while reaching" if row["failed_step"].endswith("ReachAction") else "stalled while grasping"
    if "WidthBeyondGripperOpening" in message:
        return "too wide for gripper"
    if "NoGraspGeometry" in message:
        return "no grasp geometry"
    return "other crash"


def footprint(row: dict) -> tuple[float, float]:
    scene = row.get("scene") or {}
    points = [(p["x"], p["y"]) for p in (scene.get("object_outline") or {}).get("__items__", [])]
    if len(points) < 3:
        return np.nan, np.nan
    points = np.array(points)
    sides = sorted([np.linalg.norm(points[1] - points[0]), np.linalg.norm(points[2] - points[1])])
    return sides[0], sides[1]


def load(folder: str, label: str) -> pd.DataFrame:
    items = json.loads((ROOT / folder / "results.json").read_text())["results"]["__items__"]
    rows = []
    for item in items:
        trial = item["trial"]
        measurements = item["measurements"] or {}
        direction = trial.get("grasp_direction")
        narrow, wide = footprint(item)
        rows.append(
            dict(
                survey=label,
                index=trial["index"],
                object=trial["object_name"],
                distance=trial["standing_pose"]["distance"],
                bearing=trial["standing_pose"]["bearing_degrees"],
                grasp_height=trial["grasp_height_fraction"],
                yaw=trial["object_yaw_degrees"],
                direction=direction["name"].lower() if direction else "side",
                category=categorize(item),
                message=item["message"] or "",
                lift_height=measurements.get("lift_height"),
                grasp_offset=measurements.get("grasp_offset"),
                tilt=measurements.get("object_tilt_degrees"),
                base_travel=measurements.get("base_travel"),
                duration=item.get("duration"),
                footprint_narrow=narrow,
                footprint_wide=wide,
            )
        )
    frame = pd.DataFrame(rows)
    frame["lifted"] = frame.category == "lifted"
    frame["ran"] = frame.category != "standing pose blocked"
    return frame


def object_height(name: str) -> float:
    if name in BUILT_IN_FILES:
        return float(trimesh.load(BUILT_IN / BUILT_IN_FILES[name]).extents[2])
    path = LIBRARY / f"{name}.stl"
    return float(trimesh.load(path).extents[1]) if path.exists() else np.nan


data = pd.concat([load(folder, label) for folder, label, _, _ in SURVEYS], ignore_index=True)
descriptions = {label: description for _, label, description, _ in SURVEYS}
settings = {label: setting for _, label, _, setting in SURVEYS}
labels = [label for _, label, _, _ in SURVEYS]
opening = max(float(m) for m in re.findall(r"opens only ([0-9.]+) m", " ".join(data.message)))
objects = sorted(data[data.survey == "A side h0.5"].object.unique())
sizes = (
    data[(data.survey == "A side h0.5")]
    .groupby("object")[["footprint_narrow", "footprint_wide"]]
    .median()
)
sizes["height"] = [object_height(name) for name in sizes.index]


# %% helpers


def share_table(frame: pd.DataFrame, by: list[str]) -> pd.DataFrame:
    ran = frame[frame.ran]
    grouped = ran.groupby(by).agg(run=("lifted", "size"), lifted=("lifted", "sum"))
    grouped["share"] = grouped.lifted / grouped.run
    return grouped


def percent(value: float) -> str:
    return "-" if pd.isna(value) else f"{value:.0%}"


class Report:
    """Writes text and figure pages, numbering them and collecting a table of contents."""

    def __init__(self, pdf: PdfPages):
        self.pdf = pdf
        self.page = 2
        self.contents: list[tuple[str, int]] = []
        self.figure_number = 0

    def section(self, title: str) -> None:
        self.contents.append((title, self.page + 1))

    def finish(self, figure) -> None:
        self.page += 1
        figure.text(0.5, 0.012, f"{self.page}", ha="center", fontsize=8, color="#555555")
        self.pdf.savefig(figure)
        plt.close(figure)

    def text(self, title: str, paragraphs: list[str], size: float = 9.5) -> None:
        """Paragraphs starting with '## ' are headings, with '- ' bullets; long text flows onto further pages."""
        figure = plt.figure(figsize=PAGE_PORTRAIT)
        wrapped_title = textwrap.wrap(title, 62)
        figure.text(0.07, 0.955, "\n".join(wrapped_title), fontsize=15, weight="bold", va="top", linespacing=1.3)
        y = 0.92 - 0.025 * len(wrapped_title)
        line_height = size * 0.00205
        for paragraph in paragraphs:
            heading = paragraph.startswith("## ")
            bullet = paragraph.startswith("- ")
            content = paragraph[3:] if heading else paragraph[2:] if bullet else paragraph
            width = 100 if not bullet else 96
            lines = textwrap.wrap(content, width) or [""]
            needed = len(lines) * line_height + (0.012 if heading else 0.006)
            if y - needed < 0.04:
                self.finish(figure)
                figure = plt.figure(figsize=PAGE_PORTRAIT)
                figure.text(0.07, 0.955, f"{title} (continued)", fontsize=12, weight="bold", va="top", color="#444444")
                y = 0.92
            if heading:
                y -= 0.006
            for number, line in enumerate(lines):
                x = 0.07 if not bullet else (0.085 if number else 0.072)
                prefix = "• " if bullet and number == 0 else ""
                figure.text(
                    x if not (bullet and number == 0) else 0.072,
                    y,
                    prefix + line,
                    fontsize=size + 1.5 if heading else size,
                    weight="bold" if heading else "normal",
                    va="top",
                )
                y -= line_height * (1.25 if heading else 1)
            y -= 0.006
        self.finish(figure)

    def figure(self, figure, caption: str) -> None:
        """Adds a numbered caption that explains how to read the figure."""
        self.figure_number += 1
        wrapped = textwrap.fill(f"Figure {self.figure_number}. {caption}", 165 if figure.get_figwidth() > 10 else 115)
        figure.text(0.04, 0.035, wrapped, fontsize=8, va="bottom", style="italic")
        self.finish(figure)

    def table(self, title: str, frame: pd.DataFrame, widths: list[float], rows_per_page: int = 38, note: str = "", size: float = 7) -> None:
        for start in range(0, len(frame), rows_per_page):
            chunk = frame.iloc[start : start + rows_per_page]
            figure, axis = plt.subplots(figsize=PAGE_PORTRAIT)
            axis.axis("off")
            rendered = axis.table(cellText=chunk.values, colLabels=list(chunk.columns), loc="upper center", cellLoc="center", colWidths=widths)
            rendered.auto_set_font_size(False)
            rendered.set_fontsize(size)
            rendered.scale(1, 1.35)
            for (row, column), cell in rendered.get_celld().items():
                if row == 0:
                    cell.set_facecolor("#e0e0e0")
                    cell.set_text_props(weight="bold")
            suffix = f" ({start // rows_per_page + 1}/{-(-len(frame) // rows_per_page)})" if len(frame) > rows_per_page else ""
            axis.set_title(title + suffix, fontsize=11, weight="bold")
            if note:
                figure.text(0.06, 0.03, textwrap.fill(note, 120), fontsize=7.5, style="italic")
            self.finish(figure)


def heatmap(axis, table: pd.DataFrame, title: str, xlabel: str, ylabel: str, counts: pd.DataFrame | None = None, size: float = 6):
    image = axis.imshow(table.values.astype(float), cmap="RdYlGn", vmin=0, vmax=1, aspect="auto")
    axis.set_xticks(range(table.shape[1]), [str(c) for c in table.columns], rotation=45, ha="right", fontsize=7)
    axis.set_yticks(range(table.shape[0]), [str(i) for i in table.index], fontsize=7)
    axis.set_title(title, fontsize=10)
    axis.set_xlabel(xlabel, fontsize=8)
    axis.set_ylabel(ylabel, fontsize=8)
    for (row, column), value in np.ndenumerate(table.values.astype(float)):
        if np.isnan(value):
            axis.text(column, row, "n/a", ha="center", va="center", fontsize=size, color="#777777")
            continue
        label = f"{value:.0%}"
        if counts is not None:
            label += f"\n{int(counts.values[row, column])}"
        axis.text(column, row, label, ha="center", va="center", fontsize=size)
    return image


def stacked_categories(axis, frame: pd.DataFrame, by: str, order: list, title: str, show_counts: bool = True) -> None:
    counts = frame.groupby([by, "category"]).size().unstack(fill_value=0).reindex(order).fillna(0)
    shares = counts.div(counts.sum(axis=1), axis=0)
    left = np.zeros(len(shares))
    for category in CATEGORY_ORDER:
        if category not in shares:
            continue
        axis.barh(range(len(shares)), shares[category], left=left, color=CATEGORY_COLORS[category], label=category)
        left += shares[category].values
    axis.set_yticks(range(len(shares)), [str(i) for i in shares.index], fontsize=7)
    axis.invert_yaxis()
    axis.set_xlim(0, 1)
    axis.xaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0))
    axis.set_title(title, fontsize=10)
    if show_counts:
        for row, (name, total) in enumerate(counts.sum(axis=1).items()):
            lifted = counts.loc[name].get("lifted", 0)
            axis.text(1.01, row, f"{int(lifted)}/{int(total)}", va="center", fontsize=6, transform=axis.get_yaxis_transform())


def legend_below(axis, columns: int = 4) -> None:
    axis.legend(loc="upper center", bbox_to_anchor=(0.5, -0.06), ncol=columns, fontsize=7, frameon=False)


def category_counts(frame: pd.DataFrame) -> str:
    counts = frame.category.value_counts()
    return ", ".join(f"{category} {counts[category]} ({counts[category] / len(frame):.0%})" for category in CATEGORY_ORDER if category in counts)


# %% survey facts used in the text

per_survey = data.groupby("survey").agg(trials=("ran", "size"), run=("ran", "sum"), lifted=("lifted", "sum")).reindex(labels)
per_survey["share"] = per_survey.lifted / per_survey.run
main = data[data.survey == "A side h0.5"]
main_objects = share_table(main, ["object"])
never = main_objects.query("lifted == 0").index.tolist()
reliable = main_objects.query("share >= 0.75").sort_values("share", ascending=False)
partial = main_objects.query("0 < share < 0.75").sort_values("share", ascending=False)
any_condition = share_table(data[data.survey.isin(ALL_OBJECT_SURVEYS)], ["object"])
never_anywhere = any_condition.query("lifted == 0").index.tolist()
tab = data[data.object == "DISHWASHER_TAB"]
tab_lifts = tab[tab.lifted]
cereal = data[data.object == "BREAKFAST_CEREAL"]
durations = data.dropna(subset=["duration"])


def object_list(names) -> str:
    return ", ".join(names)


with PdfPages(OUTPUT) as pdf:
    report = Report(pdf)

    # %% title page and contents are written last into reserved pages, so start with the summary
    contents_placeholder = None

    report.section("1. Summary")
    report.text(
        "HSR pick-up surveys in MuJoCo, 7-8 Dec 2026",
        [
            "This report collects every pick-up survey run on branch pick_n_place in simulation: the Toyota HSR in MuJoCo, driven by "
            "coraplex/demos/coraplex_hsr_mujoco_demo/demo-pick-up-survey.py. Each trial puts one object on a counter, drives the robot to a "
            "standing pose, runs PickUpAction and checks whether the object ends up held above the counter.",
            f"## In numbers",
            f"- {len(data)} trials in {len(labels)} result sets; {int(data.ran.sum())} ran, {int((~data.ran).sum())} were skipped because the robot would have stood inside the counter.",
            f"- {len(objects)} objects: 11 built-in meshes (cereal, milk, Coke bottle, cup, bowl, bread, spoon, big knife, whisk, milk pitcher, dishwasher tab) and {len(objects) - 11} meshes of the STL library in ~/libs/STL.",
            f"- Lifted overall: {int(data.lifted.sum())} of {int(data.ran.sum())} trials that ran ({data.lifted.sum() / data.ran.sum():.0%}).",
            "## The answers in short",
            f"- Side grasp at half height (the default) lifts {per_survey.loc['A side h0.5', 'share']:.0%} of trials. {len(reliable)} objects lift in at least 75% of trials, all tall and slim (bottles, cartons, cans, the cereal box): {object_list(reliable.index)}.",
            f"- {len(never)} of {len(objects)} objects never lifted with the default side grasp, and {len(never_anywhere)} never lifted in any condition.",
            f"- Two failure modes cause nearly every failure: the object is wider than the gripper opens ({opening * 100:.1f} cm), or the arm stalls while reaching the grasp pose of a small, low object because the hand would have to go into the counter.",
            f"- Turning objects by 90 deg ({per_survey.loc['N3 side yaw90', 'share']:.0%}) or gripping at 0.3 / 0.7 of the height ({per_survey.loc['N4 side h0.3/0.7', 'share']:.0%}) changes single objects but not the overall rate.",
            f"- Top grasp at the object's top lifts only {per_survey.loc['N2 top', 'share']:.0%}: tall objects stall while reaching over them, wide ones still exceed the opening. Only small round or bar-shaped objects (tomato, candy bar) work.",
            f"- Dishwasher tab: {len(tab_lifts)} of {int(tab.ran.sum())} trials lifted it, all with a top grasp closing at 1.15 x the tab's height, tab not turned, robot 0.45 m away. Every side grasp stalls. This is a narrow spot, not yet a reliable grasp.",
            "- Cereal box: lifts every time when gripped across its 5.8 cm side (the base demo setup). It only fails when the grasp must span the 14.7 cm face (turned 90 deg, or bearing -45 deg) or reach over the 22 cm box from above.",
            "## How to read the rest",
            "Section 2 explains the setup and every term. Section 3 compares all result sets. Section 4 explains failures by object size. Sections 5-8 go through each all-object survey. "
            "Sections 9 and 10 are about the dishwasher tab and the cereal box. Sections 11-13 cover measurements, runtime, limitations and next steps. The appendix lists every object and where the raw files are.",
        ],
    )

    # %% method
    report.section("2. Setup and definitions")
    report.text(
        "2. Setup and definitions",
        [
            "## Scene",
            "One object stands on a counter (top 0.6 x 1.0 m) in an empty world. The HSR starts at a standing pose in front of the counter. "
            "The physics run in MuJoCo at a 1 ms step. Each trial runs in its own process; several trials run in parallel (4 workers for A, 6 for the night runs).",
            "## What one trial does",
            "- Places the object at the counter's front edge region, turned by the trial's yaw, and lets the physics settle.",
            "- Drives the base to the standing pose given by distance and bearing (below).",
            "- Picks a grasp: the grasp candidate whose approach is closest to the robot's line of sight, at the trial's grasp height.",
            "- Runs PickUpAction: open gripper, reach the pre-grasp pose, reach the grasp pose (ReachAction), close the fingers on the object (GraspingAction), lift.",
            "- Measures the end state and gives one verdict.",
            "## Parameters",
            "- distance: how far the robot's base stands from the object, in metres (0.45, 0.55, 0.65).",
            "- bearing: angle of the standing pose around the object, seen from above. 0 deg = straight in front; negative = to the robot's right of the object, positive = to its left. Side surveys use -45 to 45 deg in 15 deg steps.",
            "- grasp height: where the fingers close, as a fraction of the object's height. 0.5 = middle, 1.0 = top. For the top grasp the value sets how far down the fingertips go (1.0 = tool frame at the top; above 1.0 the hand stops above the top so the fingertips, which reach about 1 cm below the tool frame, close around the upper part).",
            "- yaw: how far the object is turned on the counter, in degrees.",
            "- direction: side = gripper horizontal, approaching from the side. top = gripper pointing down, approaching from above (new --grasp-directions top option).",
            "## Outcome categories (verdicts)",
            "- lifted: the plan succeeded and the object's lowest point is at least 2 cm above the counter.",
            "- not lifted (slipped): the plan succeeded but the object is less than 2 cm above the counter: the fingers missed it or it slipped out.",
            "- stalled while reaching: a motion of ReachAction stopped approaching its goal for 5 s. In practice the hand or fingers are pressed against the counter or the object and cannot reach the grasp pose.",
            "- stalled while grasping: the same while the fingers close (GraspingAction), typically the gripper hitting the object before it is in place.",
            f"- too wide for gripper: the planned finger opening is wider than the HSR gripper opens ({opening * 100:.1f} cm). The plan stops before the arm moves (WidthBeyondGripperOpening).",
            "- no grasp geometry: no grasp could be computed for the object (only the sugar bowl).",
            "- standing pose blocked: the robot at that pose would be inside the counter, so the trial is not run. This happens at bearing +-45 deg at 0.45 m (and at 0.4 m in the tab search). Lifted shares in this report count only trials that ran.",
            "## Measurements (kept for every trial that ran)",
            "- lift height: how high the object's lowest point is above the counter at the end.",
            "- grasp offset: distance between the point where the fingers meet and the planned grasp point; small when the object is held where intended.",
            "- object tilt: how far the object's vertical axis leans, in degrees.",
            "- base travel: how far the base moved during the trial.",
            "## Result sets",
        ]
        + [f"- {label}: {descriptions[label]}. Settings: {settings[label]}." for label in labels],
    )

    # %% overview
    report.section("3. Overview of all result sets")
    overview = per_survey.copy()
    overview_rows = []
    for label in labels:
        frame = data[data.survey == label]
        ran = frame[frame.ran]
        top = ran[~ran.lifted].category.value_counts()
        overview_rows.append(
            [label, int(overview.loc[label, "trials"]), int(overview.loc[label, "run"]), int(overview.loc[label, "trials"] - overview.loc[label, "run"]),
             int(overview.loc[label, "lifted"]), percent(overview.loc[label, "share"]), frame.object.nunique(),
             f"{top.index[0]} ({top.iloc[0] / len(ran):.0%})" if len(top) else "-"]
        )
    report.table(
        "Table 1. All result sets",
        pd.DataFrame(overview_rows, columns=["result set", "trials", "ran", "blocked", "lifted", "lifted share", "objects", "most common failure (share of ran)"]),
        [0.15, 0.07, 0.06, 0.08, 0.07, 0.11, 0.08, 0.36],
        size=7.5,
        note="lifted share = lifted / ran. S and T are small exploratory runs; A, N2, N3 and N4 cover all 67 objects; N1 covers only the dishwasher tab.",
    )

    figure, axis = plt.subplots(figsize=PAGE_LANDSCAPE)
    stacked_categories(axis, data, "survey", labels, "Outcome of every trial, per result set")
    legend_below(axis)
    figure.subplots_adjust(left=0.13, right=0.9, bottom=0.2, top=0.93)
    report.figure(
        figure,
        "Each bar is one result set; its colours split all its trials (blocked ones included, in grey) by outcome. The number right of each bar is lifted / all trials. "
        "Green is success. Red (stalled while reaching) and purple (too wide) dominate every all-object survey; N1 (tab from above) is almost all yellow: the hand closes but the tab is not held.",
    )

    conditions = ["A side h0.5", "N3 side yaw90", "N4 h0.3", "N4 h0.7", "N2 top"]
    frame = data[data.survey.isin(ALL_OBJECT_SURVEYS)].copy()
    frame["condition"] = frame.survey
    frame.loc[frame.survey == "N4 side h0.3/0.7", "condition"] = "N4 h" + frame.grasp_height.map(lambda h: f"{h:.1f}")
    per_object = share_table(frame, ["object", "condition"]).share.unstack().reindex(columns=conditions)
    per_object_counts = share_table(frame, ["object", "condition"]).lifted.unstack().reindex(columns=conditions)
    per_object = per_object.assign(best=per_object.max(axis=1), base=per_object["A side h0.5"]).sort_values(["best", "base"], ascending=False)
    order = per_object.index
    per_object = per_object.drop(columns=["best", "base"])
    figure, axis = plt.subplots(figsize=(8.27, 15))
    image = heatmap(axis, per_object, "Lifted share per object and condition", "", "object", size=6)
    axis.xaxis.tick_top()
    axis.set_xticks(range(per_object.shape[1]), per_object.columns, rotation=0, ha="center", fontsize=7)
    figure.colorbar(image, ax=axis, fraction=0.04, pad=0.02, format=matplotlib.ticker.PercentFormatter(1.0))
    figure.subplots_adjust(left=0.24, right=0.95, bottom=0.07, top=0.95)
    report.figure(
        figure,
        "Rows: all 67 objects, best first. Columns: the five conditions every object was tried in. Each cell: share of the object's trials that lifted it "
        "(19 trials per object in A and N3, 19 per grasp height in N4, 18 in N2; exact counts in Table 5). The top block is the objects the HSR can pick; the long red block at the bottom never worked.",
    )

    # %% object size
    report.section("4. Why objects fail: object size")
    size_table = sizes.join(main_objects.share.rename("share_A")).join(any_condition.share.rename("share_any"))
    main_failure = main[main.ran & ~main.lifted].groupby("object").category.agg(lambda c: c.value_counts().index[0])
    size_table["failure"] = main_failure.reindex(size_table.index).fillna("lifted")
    figure, axes = plt.subplots(1, 2, figsize=PAGE_LANDSCAPE)
    for failure, group in size_table.groupby("failure"):
        color = CATEGORY_COLORS.get(failure, "#2e7d32")
        axes[0].scatter(group.footprint_narrow * 100, group.height * 100, s=20 + 200 * group.share_A, color=color, label=f"{failure} (A)", alpha=0.8, edgecolor="black", linewidth=0.3)
    for name, row in size_table.iterrows():
        axes[0].annotate(name, (row.footprint_narrow * 100, row.height * 100), fontsize=5, xytext=(2, 2), textcoords="offset points")
    axes[0].axvline(opening * 100, color="#6a1b9a", linestyle="--", linewidth=1)
    axes[0].text(opening * 100 + 0.3, axes[0].get_ylim()[1] * 0.95, f"gripper opens {opening * 100:.1f} cm", color="#6a1b9a", fontsize=7, va="top")
    axes[0].set_xlabel("narrowest side of the object's footprint (cm)")
    axes[0].set_ylabel("object height (cm)")
    axes[0].set_title("Object size vs. outcome of the default side grasp", fontsize=10)
    axes[0].legend(fontsize=6, loc="upper right")
    axes[1].scatter(size_table.height * 100, size_table.share_A, c=["#c62828" if f == "stalled while reaching" else "#6a1b9a" if f == "too wide for gripper" else "#2e7d32" if f == "lifted" else "#777777" for f in size_table.failure], s=18)
    axes[1].set_xlabel("object height (cm)")
    axes[1].set_ylabel("lifted share in A (side, 0.5)")
    axes[1].yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0))
    axes[1].set_title("Height vs. lifted share (A)", fontsize=10)
    figure.subplots_adjust(bottom=0.17, wspace=0.25)
    report.figure(
        figure,
        "Left: every object by its narrowest footprint side and its height; colour = its most common outcome in A, marker size = its lifted share in A. "
        "Objects right of the dashed line can never fit the gripper across their narrow side; those lift 0%. Right: lifted share against height. "
        "Below 13 cm only the wooden spoon lifts with a side grasp.",
    )
    tall_slim = size_table[(size_table.footprint_narrow < opening) & (size_table.height >= 0.15)]
    small = size_table[size_table.height < 0.10]
    report.text(
        "4. Why objects fail: object size (explained)",
        [
            "## Too wide",
            f"The HSR gripper opens {opening * 100:.1f} cm. The plan sends the fingers to the object's width plus a margin. If that exceeds the opening the plan stops at once with WidthBeyondGripperOpening. "
            f"Objects whose narrowest footprint side is already wider than that cannot be gripped from the side at all: {object_list(size_table[size_table.footprint_narrow >= opening].index)}.",
            "Objects that fit only across their narrow side (cereal box, all-purpose cleaner, drain cleaner) fail whenever the chosen grasp spans the wide side: when they are turned by 90 deg or the robot stands at a sharp bearing.",
            "## Too low",
            f"No object lower than 13 cm lifted with the default side grasp, except the wooden spoon ({main_objects.share['wooden_spoon']:.0%}). Objects lower than 10 cm: {object_list(small.index)}. "
            "Most of them fail with 'stalled while reaching': the arm stops making progress towards the grasp pose. The likely cause is the hand meeting the counter or the object on its way, but the survey only records that the motion stalled, not what it touched.",
            "Gripping at 0.7 instead of 0.5 rescued: " + (", ".join(f"{n} ({main_objects.share[n]:.0%} -> {v:.0%})" for n, v in share_table(data[(data.survey == 'N4 side h0.3/0.7') & (data.grasp_height == 0.7)], ['object']).share.items() if v - main_objects.share[n] >= 0.3) or "none") + ".",
            "## What works",
            f"Objects that are at least 15 cm tall and narrower than the opening mostly lift: {object_list(tall_slim[tall_slim.share_A >= 0.75].sort_values('share_A', ascending=False).index)} (75% or more). "
            "Exceptions in this group, with their most common outcome in A: " + ", ".join(f"{n} {r.share_A:.0%} ({r.failure})" for n, r in tall_slim[tall_slim.share_A < 0.75].sort_values('share_A').iterrows()) + ". "
            "The footprint is the bounding rectangle on the counter, so an object that is wider at the grasp height than its narrowest footprint side suggests can still be too wide.",
        ],
    )

    # %% per survey sections
    section_number = 5
    survey_texts = {
        "A side h0.5": "The reference: the default side grasp at half height, object not turned, at 21 standing poses (3 distances x 7 bearings).",
        "N3 side yaw90": "Same as A, but every object is turned 90 deg, so the robot faces the other side of it. For boxes and cartons this swaps which side the gripper has to span.",
        "N4 side h0.3/0.7": "Same as A, but the fingers close at 0.3 and at 0.7 of the object's height instead of 0.5. Each object therefore has 42 standing pose x height combinations.",
        "N2 top": "Top grasp: the gripper points down and closes at the top of the object (grasp height 1.0), objects at yaw 0 and 90, 9 standing poses (bearings -15/0/15, distances 0.45/0.55/0.65). Only the 9 front poses were used to keep the night run short.",
    }
    for label in ALL_OBJECT_SURVEYS:
        frame = data[data.survey == label]
        ran = frame[frame.ran]
        objects_share = share_table(frame, ["object"])
        lifted_objects = objects_share.query("lifted > 0").sort_values("share", ascending=False)
        reference = main_objects.share
        delta = (objects_share.share - reference).dropna()
        better = delta[delta >= 0.2].sort_values(ascending=False)
        worse = delta[delta <= -0.2].sort_values()
        by_distance = share_table(frame, ["distance"]).share
        by_bearing = share_table(frame, ["bearing"]).share
        paragraphs = [
            "## What was run",
            survey_texts[label] + f" Settings: {settings[label]}.",
            "## Result",
            f"{len(frame)} trials, {int(ran.shape[0])} ran, {int(ran.lifted.sum())} lifted ({ran.lifted.mean():.0%}). Outcomes of the trials that ran: {category_counts(ran)}.",
            f"Objects lifted at least once ({len(lifted_objects)}): "
            + ", ".join(f"{name} {int(row.lifted)}/{int(row.run)}" for name, row in lifted_objects.iterrows())
            + ".",
            "## Standing pose",
            "By distance: " + ", ".join(f"{d:.2f} m {s:.0%}" for d, s in by_distance.items()) + ". By bearing: " + ", ".join(f"{b:+.0f} deg {s:.0%}" for b, s in by_bearing.items()) + ".",
        ]
        if label != "A side h0.5":
            paragraphs += [
                "## Compared with A (lifted share change of 20 points or more)",
                "Better: " + (", ".join(f"{name} {reference[name]:.0%} -> {objects_share.share[name]:.0%}" for name in better.index) or "none") + ".",
                "Worse: " + (", ".join(f"{name} {reference[name]:.0%} -> {objects_share.share[name]:.0%}" for name in worse.index) or "none") + ".",
            ]
        if label == "N4 side h0.3/0.7":
            heights = share_table(frame, ["grasp_height"]).share
            paragraphs.append("By grasp height: " + ", ".join(f"{h:.1f} {s:.0%}" for h, s in heights.items()) + " (A at 0.5: " + f"{per_survey.loc['A side h0.5', 'share']:.0%}).")
        if label == "N2 top":
            yaw_share = share_table(frame, ["yaw"]).share
            paragraphs.append("By yaw: " + ", ".join(f"{y:.0f} deg {s:.0%}" for y, s in yaw_share.items()) + ".")
        report.section(f"{section_number}. {descriptions[label].split(':')[0]}: {label}")
        report.text(f"{section_number}. {descriptions[label]}", paragraphs)

        figure, axis = plt.subplots(figsize=(8.27, 14))
        object_order = objects_share.sort_values(["share", "run"], ascending=[False, True]).index.tolist()
        stacked_categories(axis, ran, "object", object_order, f"{label}: outcome per object (trials that ran)")
        legend_below(axis, 3)
        figure.subplots_adjust(left=0.25, right=0.9, bottom=0.08, top=0.97)
        report.figure(figure, f"{label}. One bar per object, best first; colours split the object's trials by outcome; the number right of the bar is lifted / ran. The colour tells why an object fails: purple = too wide, red = the reach stalls, yellow = gripped but not held.")

        figure, axes = plt.subplots(1, 2, figsize=PAGE_LANDSCAPE, gridspec_kw=dict(width_ratios=[1, 1.4]))
        pose = share_table(frame, ["distance", "bearing"])
        image = heatmap(axes[0], pose.share.unstack(), "lifted share by standing pose (all objects)", "bearing (deg)", "distance (m)", counts=pose.lifted.unstack())
        figure.colorbar(image, ax=axes[0], fraction=0.04, format=matplotlib.ticker.PercentFormatter(1.0))
        if len(lifted_objects):
            per_bearing = share_table(frame[frame.object.isin(lifted_objects.index)], ["object", "bearing"]).share.unstack()
            heatmap(axes[1], per_bearing.loc[lifted_objects.index], "objects lifted at least once: lifted share by bearing", "bearing (deg)", "object")
        figure.suptitle(descriptions[label], fontsize=11)
        figure.subplots_adjust(bottom=0.2, wspace=0.45, left=0.07, right=0.98)
        report.figure(
            figure,
            f"{label}. Left: lifted share (and count) over all objects for every standing pose; n/a = blocked pose. Since most objects never lift, this map mostly shows the few that do. "
            "Right: the objects that lifted at least once, by bearing (all distances together): this shows from which side each object can be picked.",
        )
        section_number += 1

    # %% comparisons
    report.section(f"{section_number}. Comparisons between conditions")
    side = data[data.survey.isin(["A side h0.5", "N4 side h0.3/0.7"])]
    lifted_any = share_table(side, ["object"]).query("lifted > 0").index
    by_height = share_table(side[side.object.isin(lifted_any)], ["object", "grasp_height"])
    figure, axes = plt.subplots(1, 2, figsize=PAGE_LANDSCAPE, gridspec_kw=dict(width_ratios=[1.2, 1]))
    heatmap(axes[0], by_height.share.unstack(), "side grasp: lifted share by grasp height", "grasp height (fraction of object height)", "object", counts=by_height.lifted.unstack())
    yaw_compare = share_table(data[data.survey.isin(["A side h0.5", "N3 side yaw90"])], ["object", "yaw"])
    changed = yaw_compare.share.unstack()
    changed = changed[(changed.max(axis=1) > 0)]
    heatmap(axes[1], changed, "side grasp at 0.5: object not turned vs. turned 90 deg", "object yaw (deg)", "object", counts=yaw_compare.lifted.unstack().loc[changed.index])
    figure.subplots_adjust(left=0.13, wspace=0.6, bottom=0.18)
    report.figure(
        figure,
        "Left: objects lifted at least once with a side grasp, at the three grasp heights (0.5 from A, 0.3 and 0.7 from N4). Most bottles do not care; low objects (drinking glass, soda can, pear, peanut butter jar) only work at 0.7; "
        "the cereal box is best at 0.3-0.5. Right: the same objects at yaw 0 (A) and 90 (N3). Boxes that are wider than the gripper on one side (cereal, drain cleaner) fail when turned; round objects are unaffected.",
    )
    figure, axes = plt.subplots(1, 2, figsize=PAGE_LANDSCAPE)
    for label, color in zip(ALL_OBJECT_SURVEYS, ["#1565c0", "#2e7d32", "#ef6c00", "#6a1b9a"]):
        frame = data[(data.survey == label) & data.object.isin(any_condition.query("lifted > 0").index)]
        share_table(frame, ["bearing"]).share.plot(ax=axes[0], marker="o", color=color, label=label)
        share_table(frame, ["distance"]).share.plot(ax=axes[1], marker="o", color=color, label=label)
    for axis, xlabel in zip(axes, ["bearing (deg)", "distance (m)"]):
        axis.set_xlabel(xlabel)
        axis.set_ylabel("lifted share")
        axis.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0))
        axis.set_ylim(0, 1)
        axis.grid(alpha=0.3)
        axis.legend(fontsize=8)
    axes[0].set_title("lifted share by bearing", fontsize=10)
    axes[1].set_title("lifted share by distance", fontsize=10)
    figure.subplots_adjust(bottom=0.2)
    report.figure(
        figure,
        f"Lifted share by bearing (left) and by distance (right), counting only the {len(any_condition.query('lifted > 0'))} objects that lifted at least once in any all-object survey, so objects that can never be picked do not flatten the curves. "
        "For the side grasp, distance barely matters and the bearing matters only at the edges (+-45 deg loses to width and reach problems). The top grasp (N2) is low everywhere.",
    )
    section_number += 1

    # %% dishwasher tab
    report.section(f"{section_number}. Dishwasher tab")
    tab_ran = tab[tab.ran]
    tab_by_set = tab.groupby("survey").agg(trials=("ran", "size"), ran=("ran", "sum"), lifted=("lifted", "sum"))
    n1 = data[data.survey == "N1 tab top"]
    report.text(
        f"{section_number}. Dishwasher tab",
        [
            f"The tab is 3.5 x 2.6 x 1.9 cm (coraplex/resources/objects/dishwasher_tab.stl, taken from commit 2e98855f7d). It was tried in every result set: "
            + ", ".join(f"{label} {int(row.lifted)}/{int(row.ran)} lifted" for label, row in tab_by_set.reindex([l for l in labels if l in tab_by_set.index]).iterrows())
            + f". In total {len(tab_lifts)} of {int(tab_ran.shape[0])} tab trials that ran lifted it.",
            "## Side grasp: always stalls",
            f"Every side grasp of the tab ({int(tab_ran[tab_ran.direction == 'side'].shape[0])} trials) stalled while reaching: the arm never got the horizontal gripper to the grasp pose around a 1.9 cm high object.",
            "## Top grasp: the problem and the fix",
            "The first top grasp put the tool frame at the tab's centre. The open fingertips reach about 1 cm below the tool frame, so they hit the counter and stalled 6.5 cm apart. "
            "The top grasp now uses the grasp height (move_to_grasp_height), so grasp height 1.0 puts the tool frame at the tab's top and the fingertips close around it (1.7 cm apart, measured with the diagnosis script).",
            "## Top grasp: what N1 shows",
            f"N1 tried 6 grasp heights x 2 yaws x 9 standing poses = 108 trials. Outcomes: {category_counts(n1)}. "
            "So the top grasp no longer stalls: the hand reaches the tab and closes, but in almost every trial the tab is not held when the arm lifts. "
            "The figure after next shows how: the tab stays flat on the counter at grasp heights below 1.0; from 1.0 up it is often tipped over (tilt 60-180 deg), so the fingers touch it but push it over instead of holding it.",
            "## The two lifts",
        ]
        + [f"- trial {int(r.index):04d}: top grasp at {r.grasp_height:.2f} x height, yaw {r.yaw:.0f} deg, distance {r.distance:.2f} m, bearing {r.bearing:+.0f} deg; lifted {r.lift_height * 100:.1f} cm, tilt {r.tilt:.0f} deg (held, but tipped in the fingers)." for r in tab_lifts.itertuples()]
        + [
            "Both are at 1.15, yaw 0, distance 0.45 m; at bearing +15 with the same settings the tab was not held, and at yaw 90 (gripping across the 3.5 cm side instead of the 2.6 cm side) never. "
            "Since every trial ran only once, it is open whether these two are repeatable or lucky.",
            "## What would help",
            "- Repeat the 1.15 / yaw 0 / 0.45 m configuration several times and vary the grasp height finely (1.05-1.25) and the squeeze of the fingers.",
            "- Check the finger friction and the contact parameters of the tab in MuJoCo, since the hand closes but does not hold it.",
            "- The real HSR has a suction cup in the hand that is meant for flat objects like this; the simulation does not model it yet.",
        ],
    )
    figure, axes = plt.subplots(2, 2, figsize=PAGE_LANDSCAPE)
    hy = share_table(n1, ["grasp_height", "yaw"])
    heatmap(axes[0, 0], hy.share.unstack(), "N1: lifted share, grasp height x yaw (9 poses each)", "yaw (deg)", "grasp height (x tab height)", counts=hy.lifted.unstack())
    pose = share_table(n1[(n1.grasp_height == 1.15) & (n1.yaw == 0)], ["distance", "bearing"])
    heatmap(axes[0, 1], pose.share.unstack(), "N1, grasp height 1.15, yaw 0: by standing pose", "bearing (deg)", "distance (m)", counts=pose.lifted.unstack())
    stacked_categories(axes[1, 0], n1, "grasp_height", sorted(n1.grasp_height.unique()), "N1: outcome by grasp height")
    axes[1, 0].set_ylabel("grasp height", fontsize=8)
    axes[1, 0].legend(fontsize=6, loc="lower left")
    stacked_categories(axes[1, 1], tab, "survey", [l for l in labels if l in set(tab.survey)], "dishwasher tab: outcome in every result set")
    figure.subplots_adjust(hspace=0.45, wspace=0.35, bottom=0.13)
    report.figure(
        figure,
        "Dishwasher tab. Top left: N1 lifted share and count per grasp height and yaw; only 1.15 at yaw 0 ever lifted. Top right: that cell split by standing pose; both lifts are at 0.45 m. "
        "Bottom left: N1 outcomes per grasp height: nearly all 'not lifted', i.e. the hand closes but the tab stays behind. Bottom right: the tab across all result sets: the side grasp (S, A, N3, N4 and half of T) always stalls (red).",
    )
    figure, axes = plt.subplots(1, 3, figsize=PAGE_LANDSCAPE)
    for axis, column, title, scale in [(axes[0], "lift_height", "lift height (cm)", 100), (axes[1], "tilt", "tab tilt at the end (deg)", 1), (axes[2], "grasp_offset", "grasp offset (mm)", 1000)]:
        for yaw, marker in [(0.0, "o"), (90.0, "s")]:
            subset = n1[n1.yaw == yaw]
            axis.scatter(subset.grasp_height + (0.015 if yaw else -0.015), subset[column] * scale, c=["#2e7d32" if lifted else "#c62828" for lifted in subset.lifted], marker=marker, s=16, label=f"yaw {yaw:.0f}")
        axis.set_xlabel("grasp height (x tab height)")
        axis.set_title(title, fontsize=10)
        axis.grid(alpha=0.3)
        axis.legend(fontsize=7)
    figure.subplots_adjust(bottom=0.25, wspace=0.3)
    report.figure(
        figure,
        "N1, one point per trial (circle = yaw 0, square = yaw 90; green = lifted, red = not). Lift height: nearly all trials end with the tab on the counter (0 cm; negative = it fell off the counter). "
        "Tilt: from 1.0 up the tab is often tipped over. Grasp offset: distance from the closed fingers to the grasp point on the tab at the end; about 60 cm when the arm lifted and the tab stayed on the counter, near 0 for the lifts.",
    )
    n1_table = n1.sort_values(["grasp_height", "yaw", "distance", "bearing"])[["index", "grasp_height", "yaw", "distance", "bearing", "category", "lift_height", "tilt"]].copy()
    n1_table["lift_height"] = (n1_table.lift_height * 100).map(lambda v: f"{v:.1f}")
    n1_table["tilt"] = n1_table.tilt.map(lambda v: f"{v:.0f}")
    n1_table["index"] = n1_table["index"].map(lambda v: f"{v:04d}")
    n1_table.columns = ["trial", "grasp height", "yaw", "distance", "bearing", "outcome", "lift (cm)", "tilt (deg)"]
    report.table("Table 2. Every N1 trial (dishwasher tab, top grasp)", n1_table, [0.08, 0.11, 0.07, 0.1, 0.09, 0.26, 0.1, 0.1], rows_per_page=55, size=6.5)
    t = data[data.survey == "T tab search"].sort_values(["distance", "bearing", "grasp_height", "yaw", "direction"])[["direction", "distance", "bearing", "grasp_height", "yaw", "category"]].copy()
    t.columns = ["direction", "distance", "bearing", "grasp height", "yaw", "outcome"]
    report.table("Table 3. Every trial of the evening tab search (T)", t, [0.12, 0.11, 0.1, 0.13, 0.08, 0.3], rows_per_page=55, size=6.5,
                 note="T used distance 0.4 m, where bearing -30 deg is blocked. It was stopped by hand after 38 trials. Every side grasp stalled; every top grasp ended 'not lifted'.")
    section_number += 1

    # %% cereal
    report.section(f"{section_number}. Cereal box")
    cereal_ran = cereal[cereal.ran]
    cereal_rows = []
    for label in [l for l in labels if l in set(cereal.survey)]:
        frame = cereal[cereal.survey == label]
        ran = frame[frame.ran]
        cereal_rows.append([label, len(frame), len(ran), int(ran.lifted.sum()), percent(ran.lifted.mean()), category_counts(ran[~ran.lifted]) if (~ran.lifted).any() else "-"])
    cereal_size = sizes.loc["BREAKFAST_CEREAL"]
    report.text(
        f"{section_number}. Cereal box (BREAKFAST_CEREAL)",
        [
            f"The box is 14.7 x 5.8 x 22.4 cm. The HSR gripper opens {opening * 100:.1f} cm, so the box can only be gripped across its 5.8 cm side. "
            "In the base demo setup it stands with the narrow side towards the gripper, and there it lifted every time.",
            "## Per result set",
        ]
        + [f"- {row[0]}: {row[3]}/{row[2]} lifted ({row[4]}). Failures: {row[5]}." for row in cereal_rows]
        + [
            "## Every failure explained",
            "- A, bearing -45 deg (2 trials): the closest grasp candidate from that side spans the 14.7 cm face; the plan stops with WidthBeyondGripperOpening (fingers sent 15.7 cm apart).",
            "- N3, turned 90 deg (all 19 trials that ran): the robot now faces the wide side, every grasp spans 14.7 cm, too wide.",
            "- N4, bearing -45 deg at 0.3 and 0.7: the same width problem as A.",
            "- N4, grasp height 0.7 at bearing +30/+45 (5 trials): the fingers stall while closing near the top of the box.",
            "- N2, top grasp at yaw 90 (9 trials): the grasp spans the 14.7 cm side, too wide. At yaw 0 (9 trials) the reach stalls: the arm cannot get the hand over a 22.4 cm box standing on the counter from these poses.",
            "## Conclusion",
            "Nothing is wrong with the cereal in the base demo. The failures are the survey deliberately trying poses and orientations where the grasp cannot fit. "
            "A demo that may meet the box turned should choose the grasp across the narrow side (grasp candidates are spaced by yaw around the object, so this is a matter of picking that candidate) rather than the one closest to the robot.",
        ],
    )
    figure, axis = plt.subplots(figsize=PAGE_LANDSCAPE)
    cereal_frame = cereal.copy()
    cereal_frame["condition"] = cereal_frame.survey + " | yaw " + cereal_frame.yaw.map(lambda v: f"{v:.0f}") + " | h " + cereal_frame.grasp_height.map(lambda v: f"{v:.1f}")
    pose = cereal_frame.groupby(["condition", "bearing"]).category.agg(lambda c: CATEGORY_ORDER.index(c.value_counts().index[0])).unstack()
    lifted_count = cereal_frame.groupby(["condition", "bearing"]).lifted.sum().unstack()
    total_count = cereal_frame.groupby(["condition", "bearing"]).size().unstack()
    colors = matplotlib.colors.ListedColormap(list(CATEGORY_COLORS.values()))
    axis.imshow(pose.values, cmap=colors, vmin=-0.5, vmax=len(CATEGORY_ORDER) - 0.5, aspect="auto")
    for (row, column), value in np.ndenumerate(lifted_count.values):
        if not np.isnan(value):
            axis.text(column, row, f"{int(value)}/{int(total_count.values[row, column])}", ha="center", va="center", fontsize=7, color="white")
    axis.set_xticks(range(pose.shape[1]), [f"{b:+.0f}" for b in pose.columns])
    axis.set_yticks(range(pose.shape[0]), pose.index, fontsize=7)
    axis.set_xlabel("bearing (deg)")
    for category, color in CATEGORY_COLORS.items():
        axis.bar(0, 0, color=color, label=category)
    legend_below(axis)
    axis.set_title("Cereal box: most common outcome per condition and bearing (lifted / trials over the three distances)", fontsize=10)
    figure.subplots_adjust(left=0.22, bottom=0.22)
    report.figure(
        figure,
        "Cereal box. Each row is one combination of result set, yaw and grasp height; each column a bearing. The colour is the most common outcome there, the number lifted / trials (three distances). "
        "Green everywhere in the side grasp at yaw 0 except -45 deg (purple, too wide); purple everywhere when turned 90 deg; red (stall) and purple for the top grasp.",
    )
    section_number += 1

    # %% measurements
    report.section(f"{section_number}. Measurements of the lifted trials")
    lifted = data[data.lifted & data.survey.isin(ALL_OBJECT_SURVEYS)]
    figure, axes = plt.subplots(2, 2, figsize=PAGE_LANDSCAPE)
    for axis, column, title, scale in [
        (axes[0, 0], "grasp_offset", "grasp offset: fingers to planned grasp point (mm)", 1000),
        (axes[0, 1], "tilt", "object tilt after lifting (deg)", 1),
        (axes[1, 0], "lift_height", "lift height (cm)", 100),
        (axes[1, 1], "base_travel", "base travel during the trial (cm)", 100),
    ]:
        groups = [lifted[lifted.survey == s][column].dropna() * scale for s in ALL_OBJECT_SURVEYS]
        axis.boxplot(groups, tick_labels=[f"{s}\nn={len(g)}" for s, g in zip(ALL_OBJECT_SURVEYS, groups)])
        axis.set_title(title, fontsize=10)
        axis.tick_params(labelsize=7)
        axis.grid(alpha=0.3)
    figure.subplots_adjust(hspace=0.45, bottom=0.14)
    report.figure(
        figure,
        "Only trials that lifted; n = number of trials. Box = middle half of the trials, line = median, circles = outliers. Grasp offset about 1-1.5 cm: objects are held close to the planned point. "
        "Tilt about 17 deg for side grasps: held objects end up leaning in the fingers. Lift height about 15 cm for side grasps and about 45 cm for the top grasp. "
        "Base travel: how far the base ended from its start pose, about 10 cm.",
    )
    tilt_by_object = lifted.groupby("object").tilt.median().sort_values(ascending=False)
    offset_by_object = (lifted.groupby("object").grasp_offset.median() * 1000).sort_values(ascending=False)
    report.text(
        f"{section_number}. Measurements of the lifted trials (explained)",
        [
            f"Lifted trials in the all-object surveys: {len(lifted)}.",
            "## Tilt",
            f"Median tilt over all lifted trials is {lifted.tilt.median():.0f} deg. Objects held most tilted (median): "
            + ", ".join(f"{n} {v:.0f} deg" for n, v in tilt_by_object.head(8).items())
            + ". A large tilt means the object rotated in the fingers: it is held, but would be placed crooked.",
            "## Grasp offset",
            f"Median {lifted.grasp_offset.median() * 1000:.0f} mm. Largest (median per object): "
            + ", ".join(f"{n} {v:.0f} mm" for n, v in offset_by_object.head(8).items())
            + ". Large offsets mean the object slid in the grasp or the fingers closed off-centre.",
            "## Lift height",
            f"Median {lifted.lift_height.median() * 100:.0f} cm. Every lifted trial is at least 2 cm above the counter by definition.",
        ],
    )
    section_number += 1

    # %% runtime
    report.section(f"{section_number}. Runtime")
    runtime_rows = []
    for label in labels:
        frame = durations[durations.survey == label]
        if frame.empty:
            continue
        runtime_rows.append([label, len(frame), f"{frame.duration.median():.0f}", f"{frame.duration.max():.0f}", f"{frame.duration.sum() / 3600:.1f}"])
    report.table(
        "Table 4. Runtime per trial (seconds of wall-clock time per trial process)",
        pd.DataFrame(runtime_rows, columns=["result set", "trials", "median (s)", "longest (s)", "sum (h, one worker)"]),
        [0.2, 0.1, 0.13, 0.13, 0.18],
        note="Wall-clock time: A started 23:20 and ended 01:18 with 4 workers; the night runs (6 workers) ran 01:18-06:33 (N1 7 min, N2 69 min, N3 75 min, N4 163 min). "
        "",
    )
    section_number += 1

    # %% limitations and next steps
    report.section(f"{section_number}. Limitations and next steps")
    report.text(
        f"{section_number}. Limitations and next steps",
        [
            "## Limitations",
            "- Every configuration ran once. Shares near 0% or 100% over 19 trials are solid; a single success (like the tab's) may not reproduce.",
            "- Simulation only. Friction, finger compliance and mass of the STL objects are MuJoCo defaults, not measured; the real robot's results will differ, especially for slipping objects.",
            "- The grasp choice is fixed: the candidate closest to the robot. Many 'too wide' failures would disappear if the planner chose the candidate across the narrow side.",
            "- The top grasp tests only grasp height 1.0 for all objects (N2), and nine front poses.",
            "- The STL library meshes are scaled as given in the files; some may be unrealistically large or small.",
            "- No placing was tested; this is only picking up.",
            "## Suggested next steps",
            "- Let the grasp choice prefer the candidate whose finger span fits the gripper (would rescue the cereal, drain cleaner, all-purpose cleaner when turned).",
            "- For low objects: a side grasp cannot work below ~10 cm; use the top grasp with the grasp height above the object (as for the tab) and test it for fruit, cans and cups.",
            "- Repeat the tab configuration (1.15, yaw 0, 0.45 m) 10-20 times and vary the grasp height between 1.05 and 1.25 to see whether it is repeatable.",
            "- Investigate why the top grasp of tall objects stalls while reaching (arm reach limit vs. collision) before running it again for all objects.",
        ],
    )

    # %% appendix
    report.section("Appendix A. Every object")
    appendix = pd.DataFrame(index=order)
    appendix["size (cm)"] = [f"{sizes.loc[n, 'footprint_narrow'] * 100:.1f} x {sizes.loc[n, 'footprint_wide'] * 100:.1f} x {sizes.loc[n, 'height'] * 100:.1f}" for n in order]
    counts_table = share_table(data[data.survey.isin(ALL_OBJECT_SURVEYS)].assign(condition=lambda f: np.where(f.survey == "N4 side h0.3/0.7", "N4 h" + f.grasp_height.map(lambda h: f"{h:.1f}"), f.survey)), ["object", "condition"])
    for condition in conditions:
        appendix[condition] = [f"{int(counts_table.loc[(n, condition), 'lifted'])}/{int(counts_table.loc[(n, condition), 'run'])}" for n in order]
    appendix["main failure in A"] = main_failure.reindex(order).fillna("-")
    appendix = appendix.reset_index().rename(columns={"index": "object"})
    appendix.columns = ["object", "size (cm)", "A", "N3", "N4 0.3", "N4 0.7", "N2", "main failure in A"]
    report.table(
        "Table 5. Every object: size and lifted / ran per condition",
        appendix,
        [0.22, 0.15, 0.07, 0.07, 0.08, 0.08, 0.07, 0.22],
        rows_per_page=34,
        note="size = narrow x wide footprint side x height. Built-in objects are written in capitals. Columns: lifted / ran in A (side, 0.5), N3 (side, turned 90 deg), N4 at grasp height 0.3 and 0.7, N2 (top). Order as in Figure 2 (best first).",
        size=6.5,
    )
    report.section("Appendix B. Where the raw results are")
    report.text(
        "Appendix B. Where the raw results are",
        [
            "All paths relative to the repository root /home/ubunut-merckse/libs/cram/cram-fork/cognitive_robot_abstract_machine (branch pick_n_place, uncommitted).",
        ]
        + [f"- {label}: {folder}/" for folder, label, _, _ in SURVEYS]
        + [
            "- pick-up-survey-night/night.log: start and end of every night run, one line per trial.",
            "- pick-up-survey-night/run_night.sh: the script that ran the night.",
            "## Inside each result folder",
            "- summary.md: the survey's own tables (not for T).",
            "- results.json: every trial's settings, verdict, failure message, measurements and scene. This report is built only from these files.",
            "- trials/: one JSON file per trial with its settings; logs/: one log per trial.",
            "- *.png: the survey's own figures.",
            "## Code",
            "- coraplex/demos/coraplex_hsr_mujoco_demo/demo-pick-up-survey.py: the survey (new: --grasp-directions, --until-lifted, top grasp at the grasp height).",
            "- coraplex/demos/coraplex_hsr_mujoco_demo/pick_up_survey_trials.py: trial settings, verdicts and measurements.",
            "- The script that builds this PDF: pick-up-survey-night/build_report.py (run: .venv/bin/python pick-up-survey-night/build_report.py <repository root> <output.pdf>).",
        ],
    )

# %% title page and contents in front

import subprocess  # noqa: E402

front = OUTPUT.with_suffix(".front.pdf")
with PdfPages(front) as pdf:
    figure = plt.figure(figsize=PAGE_PORTRAIT)
    figure.text(0.5, 0.72, "HSR pick-up surveys", ha="center", fontsize=28, weight="bold")
    figure.text(0.5, 0.67, "MuJoCo simulation, 7-8 December 2026", ha="center", fontsize=14)
    figure.text(0.5, 0.62, f"{len(data)} trials, {len(objects)} objects, {len(labels)} result sets", ha="center", fontsize=12, color="#444444")
    figure.text(0.5, 0.58, "branch pick_n_place, demo-pick-up-survey.py", ha="center", fontsize=10, color="#666666")
    summary = per_survey[["lifted", "run"]]
    figure.text(0.5, 0.45, f"Overall lifted: {int(data.lifted.sum())} / {int(data.ran.sum())} trials that ran ({data.lifted.sum() / data.ran.sum():.0%})", ha="center", fontsize=12)
    pdf.savefig(figure)
    plt.close(figure)
    figure = plt.figure(figsize=PAGE_PORTRAIT)
    figure.text(0.07, 0.955, "Contents", fontsize=16, weight="bold", va="top")
    y = 0.9
    for title, page in report.contents:
        figure.text(0.08, y, title, fontsize=10, va="top")
        figure.text(0.9, y, str(page), fontsize=10, va="top", ha="right")
        y -= 0.026
    figure.text(0.07, 0.06, "Figures carry a caption explaining how to read them.", fontsize=8, style="italic")
    pdf.savefig(figure)
    plt.close(figure)

combined = OUTPUT.with_suffix(".combined.pdf")
subprocess.run(["pdfunite", str(front), str(OUTPUT), str(combined)], check=True)
front.unlink()
combined.replace(OUTPUT)
print(OUTPUT, report.page, "pages")
