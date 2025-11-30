# GMMModel.py
"""
GMMModel — robust, library-first Gaussian Mixture wrapper.

Highlights:
- Clean API over sklearn.mixture.GaussianMixture
- Flexible preprocessing (custom scaler), optional on-demand PCA (for visuals)
- Professional 2D PCA plot with filled σ-bands (progressive transparency), optional 3D
- Model selection: AIC/BIC + extra metrics (Silhouette/DB/CH), optional holdout TestLL
- Cross-validation (Avg log-likelihood)
- Outlier detection (threshold or quantile) + overlay plotting
- Component pruning helper (sets K; user refits)
- Efficient K-search cache with safe invalidation via data hash + config signature
- Safer warm-start via component splitting (largest-weight component)
- Strong input validation, bounds checks, numerical guards
- Save/Load with metadata (version, timestamp); optional data hash embedding
"""

from __future__ import annotations

import os
import time
import math
import tempfile
import logging
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Tuple, Union, Literal
from datetime import datetime

import numpy as np
import joblib
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.patches import Ellipse

from sklearn.base import TransformerMixin
from sklearn.decomposition import PCA
from sklearn.metrics import (
    silhouette_score,
    davies_bouldin_score,
    calinski_harabasz_score,
)
from sklearn.mixture import GaussianMixture
from sklearn.model_selection import KFold, train_test_split
from sklearn.preprocessing import StandardScaler


# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
LOGGER = logging.getLogger("GMMModel")
if not LOGGER.handlers:
    LOGGER.setLevel(logging.INFO)


CovType = Literal["full", "diag", "tied", "spherical"]
InitType = Literal["kmeans", "random", "custom"]


# ---------------------------------------------------------------------------
# Cache key (safe invalidation)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class GridCacheKey:
    """Cache key that invalidates when data or relevant config changes."""
    k: int
    data_hash: str
    cov_type: CovType
    n_init: int
    max_iter: int
    tol: float
    use_scaler: bool
    scaler_sig: str
    random_state: Optional[int]


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------
@dataclass
class GMMConfig:
    # Core
    n_components: int = 2
    covariance_type: CovType = "full"
    n_init: int = 5
    max_iter: int = 500
    tol: float = 1e-3
    reg_covar: float = 1e-6
    random_state: Optional[int] = None
    init_params: InitType = "kmeans"      # 'kmeans' | 'random' | 'custom'

    # Custom init — validated at fit-time
    means_init: Optional[np.ndarray] = None          # (K, D)
    weights_init: Optional[np.ndarray] = None        # (K,)
    covariances_init: Optional[np.ndarray] = None    # depends on cov type

    # Preprocessing
    use_scaler: bool = True
    scaler: Optional[TransformerMixin] = field(default=None)  # if None, StandardScaler()
    # PCA for visualization (not training)
    pca_components: int = 2
    pca_on_demand: bool = True            # fit PCA only when plotting
    pca_params: Dict = field(default_factory=dict)  # e.g., {"whiten": False}

    # Saving
    save_dir: str = "./model"
    save_name: str = "gmm_model.joblib"

    # Logging
    verbose: bool = False


# ---------------------------------------------------------------------------
# Model
# ---------------------------------------------------------------------------
class GMMModel:
    __version__ = "3.0.1"

    def __init__(self, config: Optional[GMMConfig] = None):
        self.config = config or GMMConfig()
        self._validate_config()
        self.scaler: Optional[TransformerMixin] = None
        self.pca: Optional[PCA] = None
        self.gmm: Optional[GaussianMixture] = None
        self._fitted: bool = False

        if self.config.verbose:
            LOGGER.setLevel(logging.DEBUG)

        # Grid-search cache
        self._grid_cache: Dict[GridCacheKey, Dict[str, float]] = {}

        # Track last processed data signature (for metadata / cache)
        self._last_data_hash: Optional[str] = None
        self._last_data_shape: Optional[Tuple[int, int]] = None

    # -------------------------- configuration & validation --------------------

    def _validate_config(self) -> None:
        if self.config.covariance_type not in {"full", "diag", "tied", "spherical"}:
            raise ValueError("covariance_type must be one of {'full','diag','tied','spherical'}.")
        if self.config.init_params not in {"kmeans", "random", "custom"}:
            raise ValueError("init_params must be one of {'kmeans','random','custom'}.")
        if self.config.pca_components < 0:
            raise ValueError("pca_components must be >= 0.")

    def _validate_custom_inits(self, D: int) -> None:
        """Validate custom init shapes at fit-time."""
        K = self.config.n_components
        if self.config.init_params != "custom":
            return
        m = self.config.means_init
        if m is None or m.shape != (K, D):
            raise ValueError(f"means_init must have shape ({K},{D}) when init_params='custom'.")
        w = self.config.weights_init
        if w is not None:
            if w.shape != (K,):
                raise ValueError(f"weights_init must have shape ({K},).")
            if not np.isclose(np.sum(w), 1.0):
                raise ValueError("weights_init must sum to 1.")
            if np.any(w < 0):
                raise ValueError("weights_init must be non-negative.")
        c = self.config.covariances_init
        if c is not None:
            cov = self.config.covariance_type
            if cov == "full" and c.shape != (K, D, D):
                raise ValueError(f"covariances_init must have shape ({K},{D},{D}) for 'full'.")
            if cov == "diag" and c.shape != (K, D):
                raise ValueError(f"covariances_init must have shape ({K},{D}) for 'diag'.")
            if cov == "tied" and c.shape != (D, D):
                raise ValueError(f"covariances_init must have shape ({D},{D}) for 'tied'.")
            if cov == "spherical" and c.shape != (K,):
                raise ValueError(f"covariances_init must have shape ({K},) for 'spherical'.")

    # public small helpers
    def set_components(self, k: int) -> None:
        self.config.n_components = int(k)
        LOGGER.info("n_components set to %d", self.config.n_components)

    def set_pca_components(self, n_components: int) -> None:
        """Explicit PCA control; will force a refit next time you plot."""
        if n_components < 0:
            raise ValueError("pca_components must be >= 0.")
        self.config.pca_components = int(n_components)
        self.pca = None  # explicit: user changed projection dimension
        LOGGER.info("PCA components set to %d (PCA will refit on next plot).", self.config.pca_components)

    def reset_pca(self) -> None:
        self.pca = None
        LOGGER.info("PCA reset; it will be fitted on demand for the next plot.")

    def clear_cache(self) -> None:
        self._grid_cache.clear()
        LOGGER.info("Grid-search cache cleared.")

    # -------------------------------- core API --------------------------------

    def fit(self, X: np.ndarray) -> "GMMModel":
        X = self._validate_X(X)
        N, D = X.shape
        self._validate_custom_inits(D)

        LOGGER.info("Training started (K=%d, cov=%s).", self.config.n_components, self.config.covariance_type)
        t0 = time.time()

        # Scale
        if self.config.use_scaler:
            self.scaler = self.config.scaler or StandardScaler()
            Xp = self.scaler.fit_transform(X)
        else:
            self.scaler = None
            Xp = X

        # PCA (for plots) — only if not on-demand
        if not self.config.pca_on_demand and self.config.pca_components > 0:
            self._fit_pca_if_needed(Xp)

        # Build and fit GMM
        self.gmm = GaussianMixture(
            n_components=self.config.n_components,
            covariance_type=self.config.covariance_type,
            n_init=self.config.n_init,
            max_iter=self.config.max_iter,
            tol=self.config.tol,
            reg_covar=self.config.reg_covar,
            random_state=self.config.random_state,
            init_params="kmeans" if self.config.init_params in {"kmeans", "random"} else "kmeans",
            warm_start=False,
        )

        if self.config.init_params == "random":
            self.gmm.init_params = "random"
        elif self.config.init_params == "custom":
            self.gmm.means_init = np.asarray(self.config.means_init, dtype=float)
            if self.config.weights_init is not None:
                self.gmm.weights_init = np.asarray(self.config.weights_init, dtype=float)
            # Note: sklearn uses precisions_init; covariances_init kept for completeness.

        self.gmm.fit(Xp)
        self._fitted = True

        # record data hash (for metadata / cache context)
        self._last_data_hash = self._data_hash(Xp)
        self._last_data_shape = X.shape

        avg_ll = float(self.gmm.score(Xp))
        LOGGER.info(
            "Training done. n_iter=%d, avg_log_likelihood=%.6f, AIC=%.2f, BIC=%.2f",
            self.gmm.n_iter_, avg_ll, float(self.gmm.aic(Xp)), float(self.gmm.bic(Xp))
        )
        if self.config.verbose:
            LOGGER.info("Training completed in %.2fs", time.time() - t0)
        return self

    def fit_predict(self, X: np.ndarray) -> np.ndarray:
        self.fit(X)
        return self.predict(X)

    def predict(self, X: np.ndarray) -> np.ndarray:
        self._check_fitted()
        return self.gmm.predict(self._process(X))

    def predict_proba(self, X: np.ndarray) -> np.ndarray:
        self._check_fitted()
        return self.gmm.predict_proba(self._process(X))

    def score_samples(self, X: np.ndarray) -> np.ndarray:
        self._check_fitted()
        return self.gmm.score_samples(self._process(X))

    def score(self, X: np.ndarray) -> float:
        """Average log-likelihood."""
        return float(np.mean(self.score_samples(X)))

    def aic(self, X: np.ndarray) -> float:
        self._check_fitted()
        Xp = self._process(X)
        return float(self.gmm.aic(Xp))

    def bic(self, X: np.ndarray) -> float:
        self._check_fitted()
        Xp = self._process(X)
        return float(self.gmm.bic(Xp))

    def bic_adj(self, X: np.ndarray, penalty: float = 1.0) -> float:
        """Adjusted BIC with custom penalty multiplier (>=1.0)."""
        if penalty <= 0:
            raise ValueError("penalty must be > 0.")
        Xp = self._process(X)
        n_samples = Xp.shape[0]
        n_params = self._count_parameters(self.gmm)
        return -2 * float(self.gmm.score(Xp)) + penalty * n_params * math.log(n_samples)

    def sample(self, n_samples: int, random_state: Optional[int] = None) -> np.ndarray:
        self._check_fitted()
        Xs, _ = self.gmm.sample(n_samples=n_samples, random_state=random_state)
        return self._inverse_process(Xs)

    # ------------------------------ outliers ----------------------------------

    def detect_outliers(
        self,
        X: np.ndarray,
        threshold: Optional[float] = None,
        quantile: Optional[float] = 0.01,
        return_scores: bool = False,
    ) -> Union[np.ndarray, Tuple[np.ndarray, np.ndarray]]:
        """
        Flag outliers by low log-likelihood.
        - If `threshold` is provided (log p(x)), uses it.
        - Else use a lower quantile (default 1%).
        Returns: mask (True=outlier) or (mask, scores).
        """
        scores = self.score_samples(X)
        if threshold is None:
            if quantile is None or not (0 < quantile < 1):
                raise ValueError("Provide threshold or quantile in (0,1).")
            thr = float(np.quantile(scores, quantile))
        else:
            thr = float(threshold)
        mask = scores <= thr
        return (mask, scores) if return_scores else mask

    def plot_outliers_overlay(
        self,
        X: np.ndarray,
        outlier_mask: np.ndarray,
        title: str = "Outliers Overlay (PCA 2D)",
        figsize: Tuple[int, int] = (8, 7),
        save_path: Optional[str] = None,
    ) -> Axes:
        """Overlay outliers on PCA 2D projection."""
        self._check_fitted()
        Xp = self._process(X)
        self._fit_pca_if_needed(Xp)
        X_pca = self.pca.transform(Xp)

        labels = self.gmm.predict(Xp)
        cols = [mpl.colormaps.get_cmap("tab10")(i % 10) for i in range(self.config.n_components)]

        with mpl.rc_context({
            "figure.dpi": 120, "axes.spines.top": False, "axes.spines.right": False,
            "axes.grid": True, "grid.alpha": 0.25, "legend.frameon": False
        }):
            fig, ax = plt.subplots(figsize=figsize)
            # normal points
            normal = ~outlier_mask
            ax.scatter(X_pca[normal, 0], X_pca[normal, 1],
                       c=[cols[i % len(cols)] for i in labels[normal]],
                       s=14, alpha=0.65, linewidths=0, zorder=2)
            # outliers
            ax.scatter(X_pca[outlier_mask, 0], X_pca[outlier_mask, 1],
                       facecolors="none", edgecolors="red", s=50, linewidths=1.2, zorder=3, label="Outlier")

            ax.set_title(title); ax.set_xlabel("PC1"); ax.set_ylabel("PC2"); ax.grid(True, alpha=0.25)
            ax.legend(loc="best")
            ax.set_aspect("equal"); fig.tight_layout()
            if save_path:
                os.makedirs(os.path.dirname(save_path), exist_ok=True)
                fig.savefig(save_path, dpi=200, bbox_inches="tight", facecolor="white", transparent=False)
            plt.show()
            return ax

    # ------------------------------ model selection ---------------------------

    def select_k(
        self,
        X: np.ndarray,
        k_list: Iterable[int],
        covariance_type: Optional[CovType] = None,
        use_cache: bool = True,
        warm_start: bool = True,
        random_state: Optional[int] = None,
        test_split: Optional[float] = None,  # e.g., 0.2
    ) -> Dict[str, np.ndarray]:
        """
        Evaluate multiple K. Returns arrays: 'K','AIC','BIC','AvgLL','Silhouette','DB','CH'[,'TestLL'].
        - Safe cache keyed by data hash + config bits.
        - Warm-start via component splitting when K grows by +1.
        - Optional holdout (TestLL).
        """
        X = self._validate_X(X)
        Xp = self._prepare_grid_data(X)

        # Base key (without k)
        key_base = self._cache_key_base(Xp, covariance_type, random_state)

        K_vals: List[int] = []
        AIC: List[float] = []
        BIC: List[float] = []
        LL:  List[float] = []
        SIL: List[float] = []
        DB:  List[float] = []
        CH:  List[float] = []
        TestLL: List[float] = []

        # Optional train/test split
        if test_split:
            Xtr, Xte = train_test_split(
                Xp, test_size=test_split,
                random_state=random_state or self.config.random_state
            )
        else:
            Xtr, Xte = Xp, None

        last_fit: Optional[GaussianMixture] = None
        last_k: Optional[int] = None

        for k in k_list:
            # explicit cache key (fixed duplicate-arg issue)
            key = GridCacheKey(
                k=k,
                data_hash=key_base.data_hash,
                cov_type=key_base.cov_type,
                n_init=key_base.n_init,
                max_iter=key_base.max_iter,
                tol=key_base.tol,
                use_scaler=key_base.use_scaler,
                scaler_sig=key_base.scaler_sig,
                random_state=key_base.random_state,
            )

            if use_cache and key in self._grid_cache:
                res = self._grid_cache[key]
                K_vals.append(k)
                AIC.append(res["AIC"]); BIC.append(res["BIC"]); LL.append(res["AvgLL"])
                SIL.append(res["Silhouette"]); DB.append(res["DB"]); CH.append(res["CH"])
                if test_split: TestLL.append(res.get("TestLL", np.nan))
                last_fit = None; last_k = k
                if self.config.verbose:
                    LOGGER.debug(f"[select_k] K={k} loaded from cache")
                continue

            LOGGER.info(f"[select_k] Fitting K={k} ...")

            gm = GaussianMixture(
                n_components=k,
                covariance_type=covariance_type or self.config.covariance_type,
                n_init=self.config.n_init,
                max_iter=self.config.max_iter,
                tol=self.config.tol,
                reg_covar=self.config.reg_covar,
                random_state=random_state if random_state is not None else self.config.random_state,
                init_params="kmeans",
                warm_start=False,
            )

            # Warm-start via splitting largest-weight component when K increases by +1
            if warm_start and last_fit is not None and last_k is not None and k == last_k + 1:
                params = self._get_warm_start_params(
                    prev_gmm=last_fit, new_k=k, X=Xtr,
                    rng=np.random.default_rng(random_state or self.config.random_state)
                )
                if "means_init" in params:
                    gm.means_init = params["means_init"]
                if "weights_init" in params:
                    gm.weights_init = params["weights_init"]

            gm.fit(Xtr)
            last_fit = gm; last_k = k

            # Metrics
            K_vals.append(k)
            AIC.append(float(gm.aic(Xtr)))
            BIC.append(float(gm.bic(Xtr)))
            LL.append(float(gm.score(Xtr)))

            labels = gm.predict(Xtr) if k > 1 else np.zeros(len(Xtr), dtype=int)
            if k > 1 and len(np.unique(labels)) > 1:
                SIL.append(float(silhouette_score(Xtr, labels)))
                DB.append(float(davies_bouldin_score(Xtr, labels)))
                CH.append(float(calinski_harabasz_score(Xtr, labels)))
            else:
                SIL.append(np.nan); DB.append(np.nan); CH.append(np.nan)

            tll = float(gm.score(Xte)) if Xte is not None else np.nan
            if test_split:
                TestLL.append(tll)

            # Cache store
            self._grid_cache[key] = {
                "AIC": AIC[-1], "BIC": BIC[-1], "AvgLL": LL[-1],
                "Silhouette": SIL[-1], "DB": DB[-1], "CH": CH[-1],
                "TestLL": tll,
            }

        # Plot AIC/BIC
        fig, ax = plt.subplots(figsize=(7, 5))
        ax.plot(K_vals, AIC, marker="o", label="AIC")
        ax.plot(K_vals, BIC, marker="o", label="BIC")
        ax.set_xlabel("K (components)"); ax.set_ylabel("Score (lower is better)")
        ax.set_title(f"Model Selection ({covariance_type or self.config.covariance_type})")
        ax.grid(True, alpha=0.3); ax.legend(); fig.tight_layout(); plt.show()
        LOGGER.info("Visualization generated: AIC/BIC over K")

        res = {
            "K": np.array(K_vals),
            "AIC": np.array(AIC),
            "BIC": np.array(BIC),
            "AvgLL": np.array(LL),
            "Silhouette": np.array(SIL),
            "DB": np.array(DB),
            "CH": np.array(CH),
        }
        if test_split:
            res["TestLL"] = np.array(TestLL)
        return res

    def cross_validate_k(
        self,
        X: np.ndarray,
        k_list: Iterable[int],
        n_splits: int = 5,
        shuffle: bool = True,
        random_state: Optional[int] = None,
    ) -> Dict[int, float]:
        """
        K-fold cross-validated average log-likelihood (higher is better). Returns {k: mean_cv_ll}.
        """
        X = self._validate_X(X)
        Xp = self._prepare_grid_data(X)
        kf = KFold(n_splits=n_splits, shuffle=shuffle, random_state=random_state or self.config.random_state)
        out: Dict[int, float] = {}
        for k in k_list:
            ll_scores: List[float] = []
            for tr_idx, te_idx in kf.split(Xp):
                gm = GaussianMixture(
                    n_components=k,
                    covariance_type=self.config.covariance_type,
                    n_init=self.config.n_init,
                    max_iter=self.config.max_iter,
                    tol=self.config.tol,
                    reg_covar=self.config.reg_covar,
                    random_state=random_state or self.config.random_state,
                ).fit(Xp[tr_idx])
                ll_scores.append(float(gm.score(Xp[te_idx])))
            out[k] = float(np.mean(ll_scores))
        return out

    def compare_covariance_types(
        self,
        X: np.ndarray,
        types: Iterable[CovType] = ("full", "diag", "tied", "spherical"),
        k: Optional[int] = None,
    ) -> Dict[str, Dict[str, float]]:
        X = self._validate_X(X)
        Xp = self._prepare_grid_data(X)
        k = int(k or self.config.n_components)
        out: Dict[str, Dict[str, float]] = {}
        for cov in types:
            gm = GaussianMixture(
                n_components=k,
                covariance_type=cov,
                n_init=self.config.n_init,
                max_iter=self.config.max_iter,
                tol=self.config.tol,
                reg_covar=self.config.reg_covar,
                random_state=self.config.random_state,
            ).fit(Xp)
            out[cov] = {
                "AIC": float(gm.aic(Xp)),
                "BIC": float(gm.bic(Xp)),
                "AvgLL": float(gm.score(Xp)),
            }
        LOGGER.info("Covariance comparison at K=%d -> %s", k, out)
        return out

    # --------------------------------- visuals --------------------------------

    def plot_pca_ellipses(
        self,
        X: np.ndarray,
        title: str = "Gaussian Mixture (PCA 2D)",
        show_points: bool = True,
        figsize: Tuple[int, int] = (8, 7),
        std_levels: Tuple[float, ...] = (1.0, 2.0, 3.0),
        base_alpha: float = 0.50,
        alpha_decay: float = 0.50,
        component_colors: Optional[List[str]] = None,
        save_path: Optional[str] = None,
    ) -> Axes:
        """
        Professional PCA 2D plot with filled σ-bands (1σ most opaque → outer bands more transparent).
        Returns Axes for further customization.
        """
        self._check_fitted()
        Xp = self._process(X)
        self._fit_pca_if_needed(Xp)
        X_pca = self.pca.transform(Xp)

        resp = self.gmm.predict_proba(Xp)
        labels = resp.argmax(axis=1)
        conf = resp.max(axis=1)

        with mpl.rc_context({
            "figure.dpi": 120,
            "axes.spines.top": False, "axes.spines.right": False,
            "axes.grid": True, "grid.alpha": 0.25,
            "axes.titlesize": 14, "axes.labelsize": 12,
            "xtick.labelsize": 10, "ytick.labelsize": 10,
            "legend.frameon": False,
        }):
            fig, ax = plt.subplots(figsize=figsize)

            # Colors
            if component_colors is None:
                cmap_obj = mpl.colormaps.get_cmap("tab10")
                cols = [cmap_obj(i) for i in range(self.config.n_components)]
            else:
                cols = component_colors

            # σ-bands first (beneath points)
            P = self.pca.components_
            mu_center = self.pca.mean_

            for k in range(self.config.n_components):
                col = cols[k % len(cols)]
                mu_k = self.gmm.means_[k]
                cov_k = self._get_covariance_k(k)
                mu_k_p = (mu_k - mu_center) @ P.T
                cov_k_p = P @ cov_k @ P.T

                vals, vecs = np.linalg.eigh(cov_k_p)
                vals = np.maximum(vals, 1e-12)
                order = np.argsort(vals)[::-1]
                vals, vecs = vals[order], vecs[:, order]
                angle = np.degrees(np.arctan2(vecs[1, 0], vecs[0, 0]))

                # outer → inner for layering
                sigma_edgecolors = {
                    1.0: "#4a6fa5",  # muted blue
                    2.0: "#4f8a5b",  # muted green
                    3.0: "#a5494f",  # muted red
                }

                for i, s in reversed(list(enumerate(std_levels, start=1))):
                    width, height = 2 * s * np.sqrt(vals)
                    a = float(base_alpha * (alpha_decay ** (len(std_levels) - i)))
                    edge_col = sigma_edgecolors.get(s, "#000000")  # fallback muted gray

                    ax.add_patch(Ellipse(
                        xy=mu_k_p, width=width, height=height, angle=angle,
                        facecolor=col, edgecolor="#000000", lw=1.5, alpha=a, zorder=1
                    ))
            # points
            if show_points:
                ax.scatter(
                    X_pca[:, 0], X_pca[:, 1],
                    c=[cols[i % len(cols)] for i in labels],
                    s=14, alpha=np.clip(0.25 + 0.75*conf, 0.25, 1.0),
                    linewidths=0.25, edgecolors="white", zorder=3
                )

            # centers
            for k in range(self.config.n_components):
                mu_k = self.gmm.means_[k]
                mu_k_p = (mu_k - mu_center) @ P.T
                ax.scatter(mu_k_p[0], mu_k_p[1], marker="x", s=90, c="black", zorder=4)

            # legend w/weights
            handles = []
            for k in range(self.config.n_components):
                col = cols[k % len(cols)]
                w = self.gmm.weights_[k]
                h = mpl.lines.Line2D([0], [0], marker="o", color="none",
                                     markerfacecolor=col, markeredgecolor="black",
                                     markersize=8, label=f"C{k} (w={w:.2f})")
                handles.append(h)
            ax.legend(handles=handles, title="Components", loc="best")

            # titles & aspect
            ev = getattr(self.pca, "explained_variance_ratio_", None)
            subtitle = ""
            if ev is not None and len(ev) >= 2:
                subtitle = f"  •  PCA var explained: PC1 {ev[0]*100:.1f}% · PC2 {ev[1]*100:.1f}%"
            ax.set_title(f"{title}\nK={self.config.n_components}, cov={self.config.covariance_type}{subtitle}")
            ax.set_xlabel("PC1"); ax.set_ylabel("PC2")
            ax.set_aspect("equal"); ax.margins(0.05)
            fig.tight_layout()

            if save_path:
                os.makedirs(os.path.dirname(save_path), exist_ok=True)
                fig.savefig(save_path, dpi=200, bbox_inches="tight", facecolor="white", transparent=False)

            plt.show()
            LOGGER.info("Visualization generated: %s", title)
            return ax

    def plot_responsibilities(
        self,
        X: np.ndarray,
        max_rows: int = 1000,
        subsample: Optional[int] = None,
        aggregate: bool = False,
        figsize: Tuple[int, int] = (7, 5),
    ) -> Axes:
        """
        Heatmap of responsibilities with subsampling/aggregation options for large data.
        Returns Axes.
        """
        self._check_fitted()
        Xp = self._process(X)
        R = self.gmm.predict_proba(Xp)

        if subsample is not None and subsample < R.shape[0]:
            idx = np.random.default_rng(self.config.random_state).choice(R.shape[0], subsample, replace=False)
            R = R[idx]

        if aggregate and R.shape[0] > max_rows:
            chunk = int(np.ceil(R.shape[0] / max_rows))
            R = np.vstack([R[i:i+chunk].mean(axis=0) for i in range(0, R.shape[0], chunk)])

        if R.shape[0] > max_rows and not aggregate:
            R = R[:max_rows]

        fig, ax = plt.subplots(figsize=figsize)
        im = ax.imshow(R, aspect="auto", interpolation="nearest")
        fig.colorbar(im, ax=ax, label="Responsibility")
        ax.set_xlabel("Component"); ax.set_ylabel("Sample index / chunk")
        ax.set_title("Responsibilities")
        fig.tight_layout(); plt.show()
        LOGGER.info("Visualization generated: responsibilities")
        return ax

    def plot_pca_ellipses_3d(
        self,
        X: np.ndarray,
        title: str = "GMM (PCA 3D)",
        show_points: bool = True,
        figsize: Tuple[int, int] = (8, 7),
    ) -> Axes:
        """Simple 3D PCA scatter with component means (no 3D ellipsoids)."""
        self._check_fitted()
        Xp = self._process(X)
        self._fit_pca_if_needed(Xp, n_components=3)
        if self.pca.n_components_ < 3:
            raise ValueError("PCA has fewer than 3 components; set pca_components>=3 and re-plot.")
        X3 = self.pca.transform(Xp)
        resp = self.gmm.predict_proba(Xp)
        labels = resp.argmax(axis=1)
        fig = plt.figure(figsize=figsize)
        ax = fig.add_subplot(111, projection="3d")
        if show_points:
            ax.scatter(X3[:, 0], X3[:, 1], X3[:, 2], c=labels, s=8, alpha=0.7)
        P = self.pca.components_[:3]; mu_center = self.pca.mean_
        for k in range(self.config.n_components):
            mu_k = self.gmm.means_[k]; mu_k_p = (mu_k - mu_center) @ P.T
            ax.scatter(mu_k_p[0], mu_k_p[1], mu_k_p[2], c="black", marker="x", s=60)
        ax.set_title(title); plt.tight_layout(); plt.show()
        LOGGER.info("Visualization generated: %s", title)
        return ax

    # ------------------------------ pruning -----------------------------------

    def prune_components(self, min_weight: float = 0.01) -> None:
        """
        Remove components with negligible weights by refitting with fewer components.
        (Simple approach: keep components with weight >= min_weight; sets K; user should refit.)
        """
        self._check_fitted()
        keep = self.gmm.weights_ >= float(min_weight)
        k_new = int(np.sum(keep))
        if k_new < 1:
            LOGGER.warning("All components below threshold; skipping prune.")
            return
        if k_new == self.gmm.n_components:
            LOGGER.info("No components pruned.")
            return
        LOGGER.info("Pruning components: %d -> %d (min_weight=%.3f)", self.gmm.n_components, k_new, min_weight)
        self.set_components(k_new)
        LOGGER.info("Please refit the model with the original data after pruning.")

    # ------------------------------ saving/loading ----------------------------

    def save(self, path: Optional[str] = None, include_data_hash: bool = False) -> str:
        """
        Save scaler, PCA, GMM, and config.
        - Default: ./model/gmm_model.joblib; fallback to tmp dir if not writable.
        - Includes metadata (version, created ISO timestamp).
        - Optionally embed last data hash used to fit (if available).
        """
        self._check_fitted()
        target_dir = self.config.save_dir
        final_dir = target_dir
        try:
            os.makedirs(target_dir, exist_ok=True)
            _p = os.path.join(target_dir, ".write_test")
            with open(_p, "w") as f:
                f.write("ok")
            os.remove(_p)
        except Exception:
            final_dir = tempfile.gettempdir()
            LOGGER.warning("Save dir '%s' not writable. Falling back to '%s'.", target_dir, final_dir)

        final_path = path or os.path.join(final_dir, self.config.save_name)
        metadata = {
            "config": self.config,
            "scaler": self.scaler,
            "pca": self.pca,
            "gmm": self.gmm,
            "version": self.__version__,
            "created": datetime.now().isoformat(),
            "data_shape": self._last_data_shape,
        }
        if include_data_hash and self._last_data_hash:
            metadata["data_hash"] = self._last_data_hash

        joblib.dump(metadata, final_path)
        LOGGER.info("Model saved to %s", final_path)
        return final_path

    @classmethod
    def load(cls, path: str) -> "GMMModel":
        obj = joblib.load(path)
        model = cls(config=obj["config"])
        model.scaler = obj["scaler"]; model.pca = obj["pca"]; model.gmm = obj["gmm"]
        model._fitted = True
        model._last_data_shape = obj.get("data_shape")
        model._last_data_hash = obj.get("data_hash")
        LOGGER.info("Model loaded from %s (v%s, created %s).",
                    path, obj.get("version", "?"), obj.get("created", "?"))
        return model

    # -------------------------------- internals --------------------------------

    def _validate_X(self, X: np.ndarray) -> np.ndarray:
        X = np.asarray(X, dtype=float)
        if X.ndim != 2:
            raise ValueError(f"X must be 2D (n_samples, n_features); got shape {X.shape}.")
        if not np.all(np.isfinite(X)):
            bad = np.argwhere(~np.isfinite(X))
            raise ValueError(f"X contains NaN/inf at indices like {bad[:5].tolist()} (showing up to 5).")
        return X

    def _process(self, X: np.ndarray) -> np.ndarray:
        X = self._validate_X(X)
        if self.config.use_scaler and self.scaler is not None:
            return self.scaler.transform(X)
        return X

    def _inverse_process(self, Xp: np.ndarray) -> np.ndarray:
        if self.config.use_scaler and self.scaler is not None:
            return self.scaler.inverse_transform(Xp)
        return Xp

    def _get_covariance_k(self, k: int) -> np.ndarray:
        """Return covariance of component k in processed space with bounds checking."""
        if k < 0 or k >= self.gmm.n_components:
            raise IndexError(f"Component index k={k} out of bounds for K={self.gmm.n_components}.")
        cov_type = self.gmm.covariance_type
        if cov_type == "full":
            return self.gmm.covariances_[k]
        if cov_type == "diag":
            return np.diag(self.gmm.covariances_[k])
        if cov_type == "tied":
            return self.gmm.covariances_
        if cov_type == "spherical":
            return np.eye(self.gmm.means_.shape[1]) * self.gmm.covariances_[k]
        raise ValueError(f"Unknown covariance_type: {cov_type}")

    def _fit_pca_if_needed(self, Xp: np.ndarray, n_components: Optional[int] = None) -> None:
        """Fit PCA on demand; never silently increase components once set."""
        if self.config.pca_components <= 0:
            return
        target = n_components or min(self.config.pca_components, Xp.shape[1])
        if self.pca is None:
            self.pca = PCA(n_components=target, **self.config.pca_params).fit(Xp)
            return
        if self.pca.n_components_ < target:
            raise RuntimeError(
                f"PCA already fitted with {self.pca.n_components_} components; "
                f"requested {target}. Call set_pca_components({target}) or reset_pca()."
            )

    def _data_hash(self, Xp: np.ndarray) -> str:
        """Stable hash of processed data for caching/metadata (fine for moderate sizes)."""
        return joblib.hash(Xp)

    def _scaler_signature(self) -> str:
        if not self.config.use_scaler:
            return "None"
        sc = self.config.scaler or StandardScaler()
        # Signature from class name + sorted params (if available)
        params = getattr(sc, "get_params", None)
        if callable(params):
            sig = sorted(sc.get_params().items())
        else:
            sig = sorted(getattr(sc, "__dict__", {}).items())
        return f"{sc.__class__.__name__}:{sig}"

    def _cache_key_base(self, Xp: np.ndarray, covariance_type: Optional[CovType], random_state: Optional[int]) -> GridCacheKey:
        return GridCacheKey(
            k=-1,  # placeholder; replaced per K
            data_hash=self._data_hash(Xp),
            cov_type=covariance_type or self.config.covariance_type,
            n_init=self.config.n_init,
            max_iter=self.config.max_iter,
            tol=self.config.tol,
            use_scaler=self.config.use_scaler,
            scaler_sig=self._scaler_signature(),
            random_state=random_state if random_state is not None else self.config.random_state,
        )

    def _prepare_grid_data(self, X: np.ndarray) -> np.ndarray:
        if self.config.use_scaler:
            scaler = self.config.scaler or StandardScaler()
            return scaler.fit_transform(X)
        return X

    def _count_parameters(self, gm: GaussianMixture) -> int:
        """Approximate parameter count as in sklearn (for BIC-like formulas)."""
        K, D = gm.n_components, gm.means_.shape[1]
        cov_type = gm.covariance_type
        if cov_type == "full":
            cov_params = K * D * (D + 1) // 2
        elif cov_type == "tied":
            cov_params = D * (D + 1) // 2
        elif cov_type == "diag":
            cov_params = K * D
        else:  # spherical
            cov_params = K
        mean_params = K * D
        weight_params = K - 1
        return cov_params + mean_params + weight_params

    def _get_warm_start_params(
        self,
        prev_gmm: GaussianMixture,
        new_k: int,
        X: np.ndarray,
        rng: np.random.Generator,
    ) -> Dict[str, np.ndarray]:
        """
        Warm start by splitting the largest-weight component along its principal axis.
        Returns dict with means_init (and weights_init).
        """
        old_k = prev_gmm.n_components
        if new_k != old_k + 1:
            return {}

        # Identify largest component
        j = int(np.argmax(prev_gmm.weights_))
        mu_j = prev_gmm.means_[j]
        cov_type = prev_gmm.covariance_type

        # Get covariance matrix for component j (in processed space)
        if cov_type == "full":
            Sj = prev_gmm.covariances_[j]
        elif cov_type == "diag":
            Sj = np.diag(prev_gmm.covariances_[j])
        elif cov_type == "tied":
            Sj = prev_gmm.covariances_
        else:  # spherical
            Sj = np.eye(prev_gmm.means_.shape[1]) * prev_gmm.covariances_[j]

        # Principal axis
        vals, vecs = np.linalg.eigh(Sj)
        idx = int(np.argmax(vals))
        v = vecs[:, idx]
        step = 0.5 * math.sqrt(max(vals[idx], 1e-12))  # small offset along principal axis

        means_init = np.zeros((new_k, prev_gmm.means_.shape[1]))
        means_init[:old_k] = prev_gmm.means_
        means_init[j] = mu_j + step * v
        means_init[old_k] = mu_j - step * v  # new component

        # split weight between the two
        weights_init = np.copy(prev_gmm.weights_)
        wj = weights_init[j]
        weights = np.empty(new_k, dtype=float)
        weights[:old_k] = weights_init
        weights[j] = wj / 2.0
        weights[old_k] = wj / 2.0

        return {"means_init": means_init, "weights_init": weights}

    def _check_fitted(self) -> None:
        if not getattr(self, "_fitted", False) or self.gmm is None:
            raise RuntimeError("Model is not fitted yet. Call fit(X) first.")


# --------------------------- optional quick demo ---------------------------
if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    rng = np.random.default_rng(7)

    # synthetic data (2000 x 6)
    N, D, K = 2000 , 6, 3
    rng = np.random.default_rng(42)

    # random means spaced out
    means = rng.normal(loc=2.0, scale=3.0, size=(K, D))

    # diagonal covariances with reasonable spreads
    scales = rng.uniform(0.6, 1.8, size=(K, D))
    covs = np.stack([np.diag(scales[k]) for k in range(K)])

    # random weights that sum to 1
    raw_w = rng.uniform(0.1, 1.0, size=K)
    weights = raw_w / raw_w.sum()

    z = rng.choice(K, size=N, p=weights)
    X = np.vstack([rng.multivariate_normal(means[zi], covs[zi]) for zi in z])


    cfg = GMMConfig(n_components=3, covariance_type="full", random_state=42, verbose=False)
    model = GMMModel(cfg).fit(X)
    model.plot_pca_ellipses(X, title="GMM PCA Projection (σ-bands)")
    _ = model.select_k(X, k_list=range(1, 8), test_split=0.2)
    _ = model.cross_validate_k(X, k_list=range(1, 6), n_splits=3)
    model.save(include_data_hash=True)
