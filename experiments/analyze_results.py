#!/usr/bin/env python3
"""Statistical analysis, vector PDF figures, and LaTeX tables (Work Item 4.4).

Usage:
    python analyze_results.py                # tables + figures + environment.json
    python analyze_results.py --tables-only  # only the four LaTeX tables (no plotting stack needed)
"""
from __future__ import annotations

import csv
import json
import os
import platform
import sys

if os.path.isdir("/usr/local/lib/python3.12/dist-packages"):
    sys.path.insert(0, "/usr/local/lib/python3.12/dist-packages")

from typing import Dict, List, Tuple

import numpy as np
import scipy
from scipy import stats

TABLES_ONLY = "--tables-only" in sys.argv

if not TABLES_ONLY:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import osqp
    import pinocchio as pin

    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.titlesize": 11,
            "axes.labelsize": 10,
            "legend.fontsize": 9,
            "figure.dpi": 300,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )

_REPO_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
RESULTS_DIR = os.path.join(_REPO_ROOT, "experiments", "results")
FIGURES_DIR = os.path.join(_REPO_ROOT, "report", "figures")
TABLES_DIR = os.path.join(_REPO_ROOT, "report", "tables")

METHODS = ["M1", "M2", "M3", "M3-R0", "M3-SH"]
COMPARISONS = [
    ("M1", "M2"),
    ("M2", "M3"),
    ("M1", "M3"),
    ("M3", "M3-R0"),
    ("M3", "M3-SH"),
]


# ---------------------------------------------------------------------------
# Statistics helpers
# ---------------------------------------------------------------------------
def wilson_ci(k: int, n: int, z: float = 1.959963984540054) -> Tuple[float, float, float]:
    """Return (rate, low, high) in [0, 1] for Wilson 95% confidence interval."""
    if n == 0:
        return 0.0, 0.0, 0.0
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = z * np.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n) / denom
    return float(p), float(max(0.0, center - half)), float(min(1.0, center + half))


def bootstrap_median_ci(
    vals: np.ndarray, n_boot: int = 10000, seed: int = 42
) -> Tuple[float, float, float]:
    """Return (median, ci_low, ci_high) via 95% percentile bootstrap."""
    if len(vals) == 0:
        return 0.0, 0.0, 0.0
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(vals), size=(n_boot, len(vals)))
    meds = np.median(vals[idx], axis=1)
    return (
        float(np.median(vals)),
        float(np.percentile(meds, 2.5)),
        float(np.percentile(meds, 97.5)),
    )


def holm_adjust(pvals: List[float]) -> List[float]:
    """Holm-Bonferroni step-down p-value adjustment."""
    m = len(pvals)
    order = np.argsort(pvals)
    adj = np.empty(m, dtype=float)
    prev = 0.0
    for rank, idx in enumerate(order):
        val = min(1.0, pvals[idx] * (m - rank))
        val = max(val, prev)
        adj[idx] = val
        prev = val
    return adj.tolist()


def rank_biserial(x: np.ndarray, y: np.ndarray) -> float:
    """Rank-biserial correlation for paired samples (x - y)."""
    diff = x - y
    diff = diff[diff != 0.0]
    n = len(diff)
    if n == 0:
        return 0.0
    ranks = stats.rankdata(np.abs(diff))
    w_plus = float(np.sum(ranks[diff > 0]))
    w_minus = float(np.sum(ranks[diff < 0]))
    return float((w_plus - w_minus) / (n * (n + 1) / 2.0))


def exact_mcnemar(a_ok: np.ndarray, b_ok: np.ndarray) -> Tuple[float, int]:
    """Two-sided exact McNemar p-value and the number of discordant pairs."""
    n01 = int(np.sum((~a_ok) & b_ok))
    n10 = int(np.sum(a_ok & (~b_ok)))
    n = n01 + n10
    if n == 0:
        return 1.0, 0
    return float(stats.binomtest(min(n01, n10), n, 0.5, alternative="two-sided").pvalue), n


def load_e2_rows() -> List[Dict]:
    path = os.path.join(RESULTS_DIR, "e2_summary.csv")
    with open(path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def save_environment_json() -> None:
    info = {
        "python": sys.version.split()[0],
        "platform": platform.platform(),
        "numpy": np.__version__,
        "scipy": scipy.__version__,
        "pinocchio": getattr(pin, "__version__", "unknown"),
        "osqp": getattr(osqp, "__version__", "unknown"),
        "matplotlib": matplotlib.__version__,
    }
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(os.path.join(RESULTS_DIR, "environment.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)


# ---------------------------------------------------------------------------
# LaTeX formatting helpers (Vietnamese decimal comma, booktabs)
# ---------------------------------------------------------------------------
def vn(x: float, dec: int) -> str:
    """Number in text mode with a decimal comma."""
    return f"{x:.{dec}f}".replace(".", ",")


def sci(x: float, dec: int = 2) -> str:
    """Number in scientific notation as a math-mode string with a decimal comma."""
    if x == 0.0:
        return "$0$"
    mant, exp = f"{x:.{dec}e}".split("e")
    mant = mant.replace(".", "{,}")
    return f"${mant}\\times10^{{{int(exp)}}}$"


def p_fmt(p: float) -> str:
    return vn(p, 3) if p >= 1e-3 else sci(p, 2)


def write_table(name: str, lines: List[str]) -> None:
    os.makedirs(TABLES_DIR, exist_ok=True)
    with open(os.path.join(TABLES_DIR, name), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


CLASS_VN = {
    "planar": "Phẳng",
    "transition_90": "Chuyển mặt $90^\\circ$",
    "cluttered": "Địa hình chật",
}


# ---------------------------------------------------------------------------
# Tables
# ---------------------------------------------------------------------------
def generate_e1_table() -> None:
    with open(os.path.join(RESULTS_DIR, "e1_kinematics.json"), "r", encoding="utf-8") as f:
        e1 = json.load(f)
    n = int(e1["n_samples"])
    exp10 = int(round(np.log10(n))) if n > 0 else 0
    n_txt = f"$10^{{{exp10}}}$" if 10**exp10 == n else f"${n}$"
    rows = [
        (
            "Sai số của tích $\\lVert\\mathbf{T}_{AB}(\\mathbf{q})\\,\\mathbf{T}_{AB}(\\mathbf{P}\\mathbf{q})-\\mathbf{I}\\rVert_\\infty$",
            e1["max_T_prod_err"],
            "$10^{-6}$",
            1e-6,
        ),
        ("Gián đoạn vị trí đầu mút (m)", e1["max_tip_pos_err_m"], "$10^{-6}$", 1e-6),
        ("Phần dư của hệ thức Jacobian (4.5)", e1["max_jacobian_res"], "$10^{-5}$", 1e-5),
        ("Sai lệch tương đối của độ thao tác $w$", e1["max_w_rel_err"], "$10^{-5}$", 1e-5),
    ]
    lines = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Thí nghiệm E1: sai số lớn nhất của phép đổi đế trên "
        f"{n_txt} cấu hình khớp ngẫu nhiên, so với ngưỡng đạt của đặc tả.}}",
        "\\label{tab:e1_kinematics}",
        "\\small",
        "\\begin{tabularx}{\\linewidth}{Xccc}",
        "\\toprule",
        "\\textbf{Đại lượng} & \\textbf{Giá trị lớn nhất} & \\textbf{Ngưỡng} & \\textbf{Kết luận} \\\\",
        "\\midrule",
    ]
    for label, val, thr_txt, thr in rows:
        verdict = "Đạt" if val < thr else "Không đạt"
        lines.append(f"{label} & {sci(float(val), 2)} & $<{thr_txt[1:-1]}$ & {verdict} \\\\")
    lines += ["\\bottomrule", "\\end{tabularx}", "\\end{table}"]
    write_table("e1_kinematics.tex", lines)


def _by_method(rows: List[Dict]) -> Dict[str, Dict[str, Dict]]:
    by_method: Dict[str, Dict[str, Dict]] = {m: {} for m in METHODS}
    for r in rows:
        by_method[r["method"]][r["scenario_id"]] = r
    return by_method


def generate_e2_tables(rows: List[Dict]) -> Dict[str, Tuple[float, float, float]]:
    by_method = _by_method(rows)
    scens = sorted(by_method["M3"].keys())
    n_scen = len(scens)

    # 1. Main metrics
    lines = [
        "\\begin{table}[htbp]",
        "\\centering",
        f"\\caption{{Thí nghiệm E2: kết quả trên {n_scen} kịch bản. Mỗi ô là trung vị và khoảng tin cậy bootstrap $95\\%$ "
        "trong ngoặc vuông, tính trên mọi kịch bản kể cả các lượt chạy không thành công; riêng tỉ lệ thành công "
        "là tỉ lệ kèm khoảng Wilson $95\\%$.}",
        "\\label{tab:e2_main_metrics}",
        "\\resizebox{\\textwidth}{!}{%",
        "\\begin{tabular}{lccccc}",
        "\\toprule",
        "\\textbf{Chỉ tiêu} & \\textbf{M1} & \\textbf{M2} & \\textbf{M3} & \\textbf{M3-R0} & \\textbf{M3-SH} \\\\",
        "\\midrule",
    ]

    sr_data: Dict[str, Tuple[float, float, float]] = {}
    for m in METHODS:
        ok_cnt = sum(int(by_method[m][s]["success"]) for s in scens)
        p, lo, hi = wilson_ci(ok_cnt, n_scen)
        sr_data[m] = (p * 100.0, lo * 100.0, hi * 100.0)
    lines.append(
        "Tỉ lệ ghép nối thành công (\\%) & "
        + " & ".join(
            f"{vn(sr_data[m][0], 1)} [{vn(sr_data[m][1], 1)}; {vn(sr_data[m][2], 1)}]" for m in METHODS
        )
        + " \\\\"
    )

    metric_specs = [
        ("peak_f_base_N", "Lực đỉnh $\\max_t\\lVert\\mathbf{F}_{\\mathrm{base}}\\rVert$ (N)", 1),
        ("peak_m_base_Nm", "Mô-men đỉnh $\\max_t\\lVert\\mathbf{M}_{\\mathrm{base}}\\rVert$ (N$\\cdot$m)", 1),
        ("min_w", "Độ thao tác nhỏ nhất $w_{\\min}$", 3),
        ("min_d_min_mm", "Khoảng hở nhỏ nhất $d_{\\min}$ (mm)", 0),
        ("max_torque_util", "Mức sử dụng mô-men lớn nhất", 3),
        ("mean_solve_ms", "Thời gian giải trung bình mỗi chu kỳ (ms)", 2),
    ]
    for key, label, dec in metric_specs:
        cells = []
        for m in METHODS:
            vals = np.array([float(by_method[m][s][key]) for s in scens], dtype=float)
            med, lo, hi = bootstrap_median_ci(vals)
            cells.append(f"{vn(med, dec)} [{vn(lo, dec)}; {vn(hi, dec)}]")
        lines.append(f"{label} & " + " & ".join(cells) + " \\\\")
    lines += ["\\bottomrule", "\\end{tabular}%", "}", "\\end{table}"]
    write_table("e2_main_metrics.tex", lines)

    # 2. Statistical tests (Wilcoxon + Holm + rank-biserial, McNemar)
    stat_lines = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Thí nghiệm E2: năm so sánh ghép cặp đã định trước. Chỉ tiêu liên tục dùng kiểm định hạng dấu Wilcoxon "
        "trên các kịch bản mà cả hai phương pháp đều thành công; tỉ lệ thành công dùng kiểm định McNemar chính xác trên mọi kịch bản. "
        "Giá trị $p$ đã hiệu chỉnh Holm trong từng chỉ tiêu qua năm so sánh. Hệ số $r_{\\mathrm{rb}}>0$ nghĩa là "
        "phương pháp đứng trước có giá trị lớn hơn. Cột ``cặp khác biệt'' là số cặp có hiệu số khác không "
        "(hoặc số cặp bất đồng, với McNemar).}",
        "\\label{tab:e2_statistical_tests}",
        "\\small",
        "\\begin{tabular}{llcccc}",
        "\\toprule",
        "\\textbf{So sánh} & \\textbf{Chỉ tiêu} & \\textbf{Số cặp} & \\textbf{Cặp khác biệt} & \\textbf{$p$ (Holm)} & \\textbf{$r_{\\mathrm{rb}}$} \\\\",
        "\\midrule",
    ]
    for gi, (col_key, col_lbl) in enumerate(
        [
            ("peak_f_base_N", "Lực đỉnh"),
            ("peak_m_base_Nm", "Mô-men đỉnh"),
            ("min_w", "$w_{\\min}$"),
        ]
    ):
        raw_p, rbs, n_pairs_list, n_nz_list = [], [], [], []
        for ma, mb in COMPARISONS:
            xa, xb = [], []
            for s in scens:
                if int(by_method[ma][s]["success"]) == 1 and int(by_method[mb][s]["success"]) == 1:
                    xa.append(float(by_method[ma][s][col_key]))
                    xb.append(float(by_method[mb][s][col_key]))
            xa_arr, xb_arr = np.array(xa), np.array(xb)
            n_pairs_list.append(len(xa_arr))
            n_nz_list.append(int(np.sum(xa_arr != xb_arr)))
            if len(xa_arr) > 0 and not np.allclose(xa_arr, xb_arr):
                p = float(stats.wilcoxon(xa_arr, xb_arr, alternative="two-sided").pvalue)
            else:
                p = 1.0
            raw_p.append(p)
            rbs.append(rank_biserial(xa_arr, xb_arr))
        adj_p = holm_adjust(raw_p)
        for (ma, mb), npair, nnz, p_val, rb in zip(COMPARISONS, n_pairs_list, n_nz_list, adj_p, rbs):
            sign = "$+$" if rb > 0 else ("$-$" if rb < 0 else "")
            rb_txt = f"{sign}{vn(abs(rb), 2)}"
            stat_lines.append(f"{ma} -- {mb} & {col_lbl} & {npair} & {nnz} & {p_fmt(p_val)} & {rb_txt} \\\\")
        stat_lines.append("\\midrule")

    mc_p, mc_n = [], []
    for ma, mb in COMPARISONS:
        a_ok = np.array([int(by_method[ma][s]["success"]) == 1 for s in scens])
        b_ok = np.array([int(by_method[mb][s]["success"]) == 1 for s in scens])
        p_raw, n_disc = exact_mcnemar(a_ok, b_ok)
        mc_p.append(p_raw)
        mc_n.append(n_disc)
    mc_adj = holm_adjust(mc_p)
    for (ma, mb), n_disc, p_val in zip(COMPARISONS, mc_n, mc_adj):
        stat_lines.append(f"{ma} -- {mb} & Thành công (McNemar) & {n_scen} & {n_disc} & {p_fmt(p_val)} & --- \\\\")

    stat_lines += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    write_table("e2_statistical_tests.tex", stat_lines)
    return sr_data


def generate_e3_table() -> None:
    e3_csv = os.path.join(RESULTS_DIR, "e3_gazebo_validation.csv")
    with open(e3_csv, "r", encoding="utf-8") as f:
        e3_rows = list(csv.DictReader(f))

    lines = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Thí nghiệm E3: sai lệch căn quân phương chuẩn hóa (nRMS, theo giá trị đỉnh tính bằng Pinocchio) giữa "
        "lực--mô-men tại ổ neo tính bằng động lực học ngược và số đo của cảm biến sáu trục trong Gazebo Harmonic. "
        "Ngưỡng đạt của đặc tả là $10\\%$ cho cả lực lẫn mô-men.}",
        "\\label{tab:e3_gazebo_validation}",
        "\\small",
        "\\begin{tabular}{llcccc}",
        "\\toprule",
        "\\textbf{Kịch bản} & \\textbf{Lớp} & \\textbf{Số bước} & \\textbf{nRMS lực (\\%)} & \\textbf{nRMS mô-men (\\%)} & \\textbf{Kết luận} \\\\",
        "\\midrule",
    ]
    nf, nm = [], []
    for r in e3_rows:
        scen_esc = r["scenario_id"].replace("_", "\\_")
        f_pct, m_pct = float(r["nrms_force_pct"]), float(r["nrms_moment_pct"])
        nf.append(f_pct)
        nm.append(m_pct)
        verdict = "Đạt" if int(r["pass"]) == 1 else "Không đạt"
        lines.append(
            f"\\texttt{{{scen_esc}}} & {CLASS_VN.get(r['scenario_class'], r['scenario_class'])} & {r['n_steps']} & "
            f"{vn(f_pct, 1)} & {vn(m_pct, 1)} & {verdict} \\\\"
        )
    n = len(e3_rows)
    n_pass_f = sum(v <= 10.0 for v in nf)
    n_pass_m = sum(v <= 10.0 for v in nm)
    n_pass = sum(int(r["pass"]) for r in e3_rows)
    lines += [
        "\\midrule",
        f"Trung vị & & & {vn(float(np.median(nf)), 1)} & {vn(float(np.median(nm)), 1)} & \\\\",
        f"Số kịch bản đạt ngưỡng & & & {n_pass_f}/{n} & {n_pass_m}/{n} & {n_pass}/{n} \\\\",
        "\\bottomrule",
        "\\end{tabular}",
        "\\end{table}",
    ]
    write_table("e3_gazebo_validation.tex", lines)


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def generate_e2_figures(rows: List[Dict], sr_data: Dict[str, Tuple[float, float, float]]) -> None:
    by_method = _by_method(rows)
    scens = sorted(by_method["M3"].keys())

    # Fig 1: Success Rate bar + Wilson CI
    fig, ax = plt.subplots(figsize=(6.5, 3.8))
    rates = [sr_data[m][0] for m in METHODS]
    err_lo = [sr_data[m][0] - sr_data[m][1] for m in METHODS]
    err_hi = [sr_data[m][2] - sr_data[m][0] for m in METHODS]
    colors = ["#4C72B0", "#55A868", "#C44E52", "#8172B3", "#CCB974"]
    ax.bar(METHODS, rates, yerr=[err_lo, err_hi], capsize=5, color=colors, edgecolor="black", alpha=0.9)
    ax.set_ylabel("Docking Success Rate (%)")
    ax.set_ylim(0, 110)
    ax.set_title("Docking Success Rate Across 60 Seeded 3D Truss Scenarios (95% Wilson CI)")
    ax.grid(axis="y", linestyle="--", alpha=0.4)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig_e2_success_rate.pdf"))
    plt.close(fig)

    # Fig 2: Peak Base Reaction Force & Moment
    fig, axes = plt.subplots(1, 2, figsize=(10.0, 4.0))
    for ax_i, (key, ylabel) in enumerate(
        [("peak_f_base_N", "Peak Base Force ||F_base|| (N)"), ("peak_m_base_Nm", "Peak Base Moment ||M_base|| (Nm)")]
    ):
        data = [np.array([float(by_method[m][s][key]) for s in scens]) for m in METHODS]
        bp = axes[ax_i].boxplot(data, tick_labels=METHODS, patch_artist=True, showfliers=False)
        for patch, c in zip(bp["boxes"], colors):
            patch.set_facecolor(c)
            patch.set_alpha(0.65)
        for idx, vals in enumerate(data, start=1):
            jitter = np.random.default_rng(idx).uniform(-0.12, 0.12, size=len(vals))
            axes[ax_i].scatter(np.full_like(vals, idx) + jitter, vals, s=10, color="black", alpha=0.45)
        axes[ax_i].set_ylabel(ylabel)
        axes[ax_i].grid(axis="y", linestyle="--", alpha=0.4)
    fig.suptitle("Peak Anchor Reaction Force and Moment Across Benchmark Methods")
    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig_e2_reaction_wrench.pdf"))
    plt.close(fig)

    # Fig 3: Manipulability & Clearance
    fig, axes = plt.subplots(1, 2, figsize=(10.0, 4.0))
    for ax_i, (key, ylabel) in enumerate(
        [("min_w", "Minimum Manipulability w(q)"), ("min_d_min_mm", "Minimum Obstacle Clearance (mm)")]
    ):
        data = [np.array([float(by_method[m][s][key]) for s in scens]) for m in METHODS]
        bp = axes[ax_i].boxplot(data, tick_labels=METHODS, patch_artist=True, showfliers=False)
        for patch, c in zip(bp["boxes"], colors):
            patch.set_facecolor(c)
            patch.set_alpha(0.65)
        axes[ax_i].set_ylabel(ylabel)
        axes[ax_i].grid(axis="y", linestyle="--", alpha=0.4)
    fig.suptitle("Minimum Manipulability and Obstacle Clearance Distributions")
    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig_e2_manip_clearance.pdf"))
    plt.close(fig)

    # Fig 4: QP Solve Time histogram (M3)
    m3_times = np.array([float(by_method["M3"][s]["mean_solve_ms"]) for s in scens])
    fig, ax = plt.subplots(figsize=(6.0, 3.8))
    ax.hist(m3_times, bins=15, color="#C44E52", edgecolor="black", alpha=0.85)
    ax.axvline(10.0, color="black", linestyle="--", linewidth=1.5, label="10 ms cycle budget (100 Hz)")
    ax.set_xlabel("Mean QP Solve Time per Step (ms)")
    ax.set_ylabel("Scenario Count")
    ax.set_title("M3 Reaction-Aware QP Solver Runtime Distribution")
    ax.legend()
    ax.grid(axis="y", linestyle="--", alpha=0.4)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig_e2_qp_runtime.pdf"))
    plt.close(fig)


def generate_e3_figures() -> None:
    # Gazebo vs Pinocchio wrench overlay plot
    dyn_csv = os.path.join(RESULTS_DIR, "gazebo_dynamics_validation.csv")
    if os.path.isfile(dyn_csv):
        data = np.loadtxt(dyn_csv, delimiter=",", skiprows=1)
        t = data[:, 0]
        f_pin = np.linalg.norm(data[:, 2:5], axis=1)
        m_pin = np.linalg.norm(data[:, 5:8], axis=1)
        f_gz = np.linalg.norm(data[:, 8:11], axis=1)
        m_gz = np.linalg.norm(data[:, 11:14], axis=1)

        fig, axes = plt.subplots(2, 1, figsize=(8.0, 5.2), sharex=True)
        axes[0].plot(t, f_pin, label="Pinocchio RNEA", linewidth=1.6, color="#1f77b4")
        axes[0].plot(t, f_gz, "--", label="Gazebo FT Sensor", linewidth=1.4, color="#d62728")
        axes[0].set_ylabel("||F_base|| (N)")
        axes[0].legend()
        axes[0].grid(True, linestyle="--", alpha=0.4)

        axes[1].plot(t, m_pin, label="Pinocchio RNEA", linewidth=1.6, color="#1f77b4")
        axes[1].plot(t, m_gz, "--", label="Gazebo FT Sensor", linewidth=1.4, color="#d62728")
        axes[1].set_ylabel("||M_base|| (Nm)")
        axes[1].set_xlabel("Time (s)")
        axes[1].legend()
        axes[1].grid(True, linestyle="--", alpha=0.4)

        fig.suptitle("Zero-G Gazebo Harmonic FT Sensor vs Pinocchio RNEA Base Wrench")
        fig.tight_layout()
        fig.savefig(os.path.join(FIGURES_DIR, "fig_e3_gazebo_overlay.pdf"))
        plt.close(fig)

    # 3D multi-step trajectory snapshot (isometric projection on 90-deg corner truss)
    fig, ax = plt.subplots(figsize=(6.8, 4.8))
    pts = np.array(
        [
            [0.0, 0.0, 0.0],
            [0.8, 0.5, 0.0],
            [1.6, 0.0, 0.0],
            [2.0, 0.5, 0.9],
            [2.0, 0.0, 1.7],
            [2.0, 0.5, 2.5],
        ]
    )

    def iso(p: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        return p[:, 0] + 0.55 * p[:, 1], p[:, 2] + 0.35 * p[:, 1]

    px, py = iso(pts)
    # Truss rails (horizontal z=0 and vertical x=2.0)
    h1x, h1y = iso(np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]]))
    h2x, h2y = iso(np.array([[0.0, 0.5, 0.0], [2.0, 0.5, 0.0]]))
    v1x, v1y = iso(np.array([[2.0, 0.0, 0.0], [2.0, 0.0, 2.6]]))
    v2x, v2y = iso(np.array([[2.0, 0.5, 0.0], [2.0, 0.5, 2.6]]))
    ox, oy = iso(np.array([[1.2, -0.5, 0.0], [1.2, -0.5, 1.2]]))

    for rx, ry in [(h1x, h1y), (h2x, h2y), (v1x, v1y), (v2x, v2y)]:
        ax.plot(rx, ry, color="#7f7f7f", linewidth=1.5, alpha=0.7)
    ax.plot(ox, oy, color="#d62728", linewidth=3.0, label="Obstacle Strut")
    ax.plot(px, py, "-o", linewidth=2.2, markersize=7, color="#1f77b4", label="Inchworm 90° Traversal")
    for idx, (xi, yi) in enumerate(zip(px, py)):
        ax.annotate(f"S{idx}", (xi, yi), textcoords="offset points", xytext=(6, 4), fontsize=8)
    ax.set_xlabel("Isometric X + 0.55 Y (m)")
    ax.set_ylabel("Isometric Z + 0.35 Y (m)")
    ax.set_title("Multi-Step 3D Truss Traversal with 90° Plane Transition")
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.35)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGURES_DIR, "fig_truss_trajectory_3d.pdf"))
    plt.close(fig)


def main() -> None:
    os.makedirs(FIGURES_DIR, exist_ok=True)
    os.makedirs(TABLES_DIR, exist_ok=True)
    generate_e1_table()
    rows = load_e2_rows()
    sr_data = generate_e2_tables(rows)
    generate_e3_table()
    if TABLES_ONLY:
        print(f"Generated tables in {TABLES_DIR} (figures untouched)")
        return
    save_environment_json()
    generate_e2_figures(rows, sr_data)
    generate_e3_figures()
    print(f"Generated figures in {FIGURES_DIR} and tables in {TABLES_DIR}")


if __name__ == "__main__":
    main()
