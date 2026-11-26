# Paper figure style: square figure and plot, one font size, full frame, dotted grid and
# inward ticks.
#


import os

SIZE = 3.6           # inches, width and height
FONT = 9             # pt, every text of the figure
SMALL_FONT = 6.5     # pt, category names side by side on a crowded axis
GRID = '#c4c4c4'     # dotted grid, lighter than any rule drawn on top of it
DIVIDER = '#969696'  # rule between groups of boxes, darker than the grid

# Strong colors that stay apart on paper. Each scenario keeps its color in every figure.
PALETTE = {
    'black': '#000000',
    'green': '#008a2e',
    'red': '#ff2626',
    'blue': '#2962ff',
    'orange': '#ff8c00',
    'purple': '#9400d3',
}


def paper_figure():
    """(fig, ax) of a square figure with the paper fonts set."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'sans-serif', 'font.size': FONT,
                         'font.sans-serif': ['Arial', 'Liberation Sans', 'Nimbus Sans', 'DejaVu Sans'],
                         # TrueType fonts in the PDF, not Type 3.
                         'pdf.fonttype': 42})
    return plt.subplots(figsize=(SIZE, SIZE))


def paper_axes(ax, xlabel, ylabel, xgrid=True):
    """Labels, square plot, full frame, dotted grid and inward ticks. xgrid=False keeps only the"""
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_box_aspect(1)
    ax.grid(axis='both' if xgrid else 'y', color=GRID, linestyle=':', linewidth=0.8)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_visible(True)
        spine.set_color('black')
        spine.set_linewidth(0.8)
    ax.tick_params(direction='in', length=3.5, width=0.8, colors='black')


def paper_shared_zero(ax):
    """A single 0 at the corner when both axes start at 0."""
    from matplotlib.ticker import FuncFormatter
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: '' if v == 0 else f'{v:g}'))


def paper_legend(ax, loc):
    """Legend in an opaque box, so the grid does not cross it."""
    ax.legend(loc=loc, frameon=True, facecolor='white', edgecolor='#cccccc', framealpha=1.0,
              fancybox=False, borderpad=0.4, handlelength=1.8)


def tint(color, strength=0.35):
    """Light, opaque version of a color, for the inside of a box."""
    rgb = [int(color[i:i + 2], 16) for i in (1, 3, 5)]
    return '#' + ''.join(f'{round(255 - (255 - v) * strength):02x}' for v in rgb)


def paper_boxplot(ax, data, colors, labels, dividers=()):
    """Box plot with a light fill and a strong edge of each color, no hatching, black median,"""
    box = ax.boxplot(data, widths=0.55, patch_artist=True, showmeans=True,
                     medianprops={'color': 'black', 'linewidth': 1.4},
                     meanprops={'marker': 'D', 'markersize': 4.5, 'markerfacecolor': 'white',
                                'markeredgecolor': 'black', 'markeredgewidth': 1.0},
                     flierprops={'marker': 'o', 'markersize': 3, 'markeredgewidth': 0.8})
    for i, color in enumerate(colors):
        box['boxes'][i].set(facecolor=tint(color), edgecolor=color, linewidth=1.2)
        for part in ('whiskers', 'caps'):
            for line in box[part][2 * i:2 * i + 2]:
                line.set(color=color, linewidth=1.2)
        box['fliers'][i].set(markerfacecolor='none', markeredgecolor=color)
    for x in dividers:
        ax.axvline(x, color=DIVIDER, linewidth=0.8)
    ax.set_xticks(range(1, len(labels) + 1), labels)
    ax.tick_params(axis='x', labelsize=SMALL_FONT)
    return box


def save_paper_figure(fig, path):
    """Writes <path>.pdf for LaTeX and <path>.png for a quick look."""
    import matplotlib.pyplot as plt
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    fig.tight_layout(pad=0.3)
    for ext in ('pdf', 'png'):
        fig.savefig(f'{path}.{ext}', dpi=300)
    plt.close(fig)
