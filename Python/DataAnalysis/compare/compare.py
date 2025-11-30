import math
import numpy as np
import pandas as pd
import matplotlib.pyplot
import seaborn as sns
import matplotlib.pyplot as plt
from scipy.stats import gaussian_kde , norm

def compare_normal_for_column(
    dfGen,
    dfGood,
    column: str,
    title: str | None = None,
    bins: int = 30
) -> None:
    """
    Compare dfGen and dfGood for a single column by:
    - plotting histograms (density)
    - plotting fitted normal distributions (mean & std) for each df.
    """

    if column not in dfGen.columns:
        raise ValueError(f"Column '{column}' not in dfGen.")
    if column not in dfGood.columns:
        raise ValueError(f"Column '{column}' not in dfGood.")

    # same sample size
    n = min(len(dfGen), len(dfGood))
    gen = dfGen[column].dropna().sample(n, random_state=0)
    good = dfGood[column].dropna().sample(n, random_state=0)

    # shared x range
    xmin = min(gen.min(), good.min())
    xmax = max(gen.max(), good.max())
    x = np.linspace(xmin, xmax, 300)

    # fit normals
    mu_gen, sigma_gen = gen.mean(), gen.std(ddof=1)
    mu_good, sigma_good = good.mean(), good.std(ddof=1)

    plt.figure(figsize=(8, 5))

    # histograms (normalized)
    plt.hist(gen, bins=bins, density=True, alpha=0.4, label="dfGen hist")
    plt.hist(good, bins=bins, density=True, alpha=0.4, label="dfGood hist")

    # normal PDFs
    plt.plot(x, norm.pdf(x, mu_gen, sigma_gen), linewidth=2, label=f"dfGen normal (μ={mu_gen:.2f}, σ={sigma_gen:.2f})")
    plt.plot(x, norm.pdf(x, mu_good, sigma_good), linewidth=2, linestyle="--",
             label=f"dfGood normal (μ={mu_good:.2f}, σ={sigma_good:.2f})")

    plt.xlabel(column)
    plt.ylabel("Density")
    plt.title(title if title is not None else f"Normal fit comparison for '{column}'")
    plt.legend()
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.show()

def plot_dists_for_df(df: pd.DataFrame, cols=None, bins: int = 30):
    """
    For one DataFrame, plot histogram + KDE for all (or selected) numeric columns.
    """
    if cols is None:
        # take only numeric columns by default
        cols = df.select_dtypes(include=np.number).columns.tolist()
    else:
        # keep only cols that exist
        cols = [c for c in cols if c in df.columns]

    if not cols:
        raise ValueError("No valid numeric columns to plot.")

    for col in cols:
        data = df[col].dropna()
        if len(data) == 0:
            continue

        # histogram range
        xmin, xmax = data.min(), data.max()
        x_vals = np.linspace(xmin, xmax, 200)

        # KDE
        kde = gaussian_kde(data)
        kde_vals = kde(x_vals)

        plt.figure(figsize=(7, 4))
        # histogram
        plt.hist(data, bins=bins, density=True, alpha=0.5, label="hist")
        # KDE curve
        plt.plot(x_vals, kde_vals, linewidth=2, label="KDE")

        plt.title(f"Distribution of {col}")
        plt.xlabel(col)
        plt.ylabel("Density")
        plt.grid(alpha=0.3)
        plt.legend()
        plt.tight_layout()
        plt.show()

def compare_dfs(dfGen, dfGood) -> None:
    cols = ["F", "Error", "speed", "dot"]
    
    for col in cols:
        # make them the same size
        n = min(len(dfGen), len(dfGood))
        dfGen_sample = dfGen[col].sample(n, random_state=0)
        dfGood_sample = dfGood[col].sample(n, random_state=0)

        # common bin edges so shapes are comparable
        bins = 30
        xmin = min(dfGen_sample.min(), dfGood_sample.min())
        xmax = max(dfGen_sample.max(), dfGood_sample.max())
        bin_edges = np.linspace(xmin, xmax, bins)

        plt.figure(figsize=(6, 4))
        plt.hist(dfGen_sample, bins=bin_edges, alpha=0.5, label="dfGen")
        plt.hist(dfGood_sample, bins=bin_edges, alpha=0.5, label="dfGood")
        plt.title(f"Distribution of {col}")
        plt.legend()
        plt.tight_layout()
        plt.show()

        
def plot(dfgen: pd.DataFrame, df: pd.DataFrame, column: str, title: str = None):
    if column not in dfgen.columns:
        raise ValueError(f"Column '{column}' not found in dfgen.")
    if column not in df.columns:
        raise ValueError(f"Column '{column}' not found in df.")

    plt.figure(figsize=(10, 5))

    plt.plot(dfgen[column], label="dfGen", linewidth=2)
    plt.plot(df[column], label="df", linewidth=2)

    plt.xlabel("Index")
    plt.ylabel(column)
    plt.title(title if title else column)

    plt.legend()
    plt.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.show()



dfGen = pd.read_csv(r"generated_clean.csv")
dfGood = pd.read_csv(r"PNN(good)_clean.csv")
dfBad = pd.read_csv(r"PNN(bad)_clean.csv")


# compare_normal_for_column(dfGen,dfGood,"F")
plot_dists_for_df(dfGen,cols=["F","speed","Error"])
plot_dists_for_df(dfGood,cols=["F","speed","Error"])

# compare_dfs(dfGen,dfGood)





