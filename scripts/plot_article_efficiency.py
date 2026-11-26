#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path

from paper_style import PALETTE, paper_axes, paper_figure, save_paper_figure


OUTPUT_FOLDER = Path(__file__).resolve().parents[1] / "article" / "figures"
STRATEGIES = ("Local", "Direta", "Fixa", "Adaptativa")
# Strategy colors match the seminar slides.
COLORS = (PALETTE["blue"], PALETTE["green"], PALETTE["orange"], PALETTE["purple"])
# Totals over the 18 missions of each strategy in results/evaluation/.
METRICS = {
    "efficiency_stops": ("Paradas (# paradas)", (21, 13, 8, 8), 0),
    "efficiency_planner_calls": ("Chamadas ao planejador (# chamadas)", (36, 31, 26, 26), 0),
    "efficiency_planning_time": ("Tempo de planejamento por VANT (s)", (9.12, 80.11, 76.21, 77.80), 2),
}


def decimal_comma(value: float, digits: int) -> str:
    """Format a number in the Brazilian Portuguese style."""
    return f"{value:.{digits}f}".replace(".", ",")


def plot_metric(name: str, ylabel: str, values: tuple[float, ...], digits: int) -> None:
    """Draw one bar per strategy with its value above the bar."""
    figure, axes = paper_figure()
    positions = range(len(STRATEGIES))
    axes.bar(positions, values, width=0.6, color=COLORS, edgecolor="black", linewidth=0.8)
    for position, value in zip(positions, values):
        axes.text(position, value * 1.02, decimal_comma(value, digits), ha="center", va="bottom")
    axes.set_xticks(list(positions), STRATEGIES)
    axes.set_ylim(0, max(values) * 1.15)
    paper_axes(axes, "Estratégia", ylabel, xgrid=False)
    axes.yaxis.set_major_formatter(lambda tick, _: decimal_comma(tick, 0))
    save_paper_figure(figure, str(OUTPUT_FOLDER / name))


def main() -> None:
    """Draw every efficiency chart of the article."""
    for name, (ylabel, values, digits) in METRICS.items():
        plot_metric(name, ylabel, values, digits)


if __name__ == "__main__":
    main()
