"""独立教学 Demo 1：卡尔曼滤波估计路面附着系数。

状态仅为 x=[v, mu]^T；不包含、不估计整车质量。
运行后生成 outputs/friction_estimation.png 与 friction_summary.json。
"""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np


G = 9.81
ROOT = Path(__file__).resolve().parent
OUTPUT_DIR = ROOT / "outputs"
plt.rcParams["font.sans-serif"] = [
    "Microsoft YaHei",
    "SimHei",
    "Noto Sans CJK SC",
    "DejaVu Sans",
]
plt.rcParams["axes.unicode_minus"] = False


def joseph_update(
    p_pred: np.ndarray, k_gain: np.ndarray, h_mat: np.ndarray, r_cov: np.ndarray
) -> np.ndarray:
    """Joseph 形式协方差更新。"""
    identity = np.eye(p_pred.shape[0])
    correction = identity - k_gain @ h_mat
    return correction @ p_pred @ correction.T + k_gain @ r_cov @ k_gain.T


def run_demo(seed: int = 7) -> dict[str, float]:
    """由车速和纵向加速度独立估计路面附着系数。"""
    rng = np.random.default_rng(seed)
    dt = 0.02
    time = np.arange(0.0, 6.0 + dt, dt)

    # 3 s 时从干燥路面进入湿滑路面；假设 ABS 使轮胎接近附着极限。
    mu_true = np.where(time < 3.0, 0.85, 0.35)
    acceleration_true = -G * mu_true
    velocity_true = np.empty_like(time)
    velocity_true[0] = 38.0
    for index in range(1, time.size):
        velocity_true[index] = (
            velocity_true[index - 1] + acceleration_true[index - 1] * dt
        )

    sigma_velocity = 0.25
    sigma_acceleration = 0.45
    velocity_measured = velocity_true + rng.normal(0.0, sigma_velocity, time.size)
    acceleration_measured = acceleration_true + rng.normal(
        0.0, sigma_acceleration, time.size
    )

    # x=[v, mu]^T；这里没有质量状态。
    a_mat = np.array([[1.0, -G * dt], [0.0, 1.0]])
    h_mat = np.array([[1.0, 0.0], [0.0, -G]])
    q_cov = np.diag([0.015**2, 0.008**2])
    r_cov = np.diag([sigma_velocity**2, sigma_acceleration**2])

    x_hat = np.array([velocity_measured[0], 0.60])
    p_cov = np.diag([1.0**2, 0.30**2])
    estimates = np.empty((time.size, 2))
    mu_standard_deviation = np.empty(time.size)
    innovations = np.empty((time.size, 2))

    for index in range(time.size):
        # 1. 预测
        x_pred = a_mat @ x_hat
        p_pred = a_mat @ p_cov @ a_mat.T + q_cov

        # 2. 创新
        measurement = np.array(
            [velocity_measured[index], acceleration_measured[index]]
        )
        innovation = measurement - h_mat @ x_pred
        innovation_cov = h_mat @ p_pred @ h_mat.T + r_cov

        # 3. 增益与更新
        k_gain = np.linalg.solve(innovation_cov, h_mat @ p_pred).T
        x_hat = x_pred + k_gain @ innovation
        p_cov = joseph_update(p_pred, k_gain, h_mat, r_cov)

        estimates[index] = x_hat
        mu_standard_deviation[index] = np.sqrt(p_cov[1, 1])
        innovations[index] = innovation

    mu_estimated = estimates[:, 1]
    ci_low = mu_estimated - 1.96 * mu_standard_deviation
    ci_high = mu_estimated + 1.96 * mu_standard_deviation
    evaluation_mask = ((time > 1.0) & (time < 2.8)) | (time > 4.0)
    rmse_mu = float(
        np.sqrt(np.mean((mu_estimated[evaluation_mask] - mu_true[evaluation_mask]) ** 2))
    )

    figure, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    axes[0].plot(time, velocity_true, label="真实车速", linewidth=2)
    axes[0].scatter(
        time[::5], velocity_measured[::5], label="车速测量", s=9, alpha=0.45
    )
    axes[0].plot(time, estimates[:, 0], label="KF 车速估计", linewidth=1.5)
    axes[0].set_ylabel("v (m/s)")
    axes[0].legend(loc="best")
    axes[0].grid(alpha=0.3)

    axes[1].plot(time, mu_true, label="真实 μ", linewidth=2)
    axes[1].plot(time, mu_estimated, label="KF 估计 μ", linewidth=1.5)
    axes[1].fill_between(time, ci_low, ci_high, alpha=0.22, label="95% 置信带")
    axes[1].set_ylabel("μ")
    axes[1].set_ylim(0.15, 1.05)
    axes[1].legend(loc="best")
    axes[1].grid(alpha=0.3)

    axes[2].plot(time, innovations[:, 1], label="加速度创新")
    axes[2].axhline(0.0, color="black", linewidth=0.8)
    axes[2].set_xlabel("时间 (s)")
    axes[2].set_ylabel("ν_a (m/s²)")
    axes[2].legend(loc="best")
    axes[2].grid(alpha=0.3)

    figure.suptitle(f"独立 Demo：路面附着系数估计（稳态 RMSE={rmse_mu:.4f}）")
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "friction_estimation.png", dpi=170)
    plt.close(figure)

    # GitHub README 配套动态可视化：逐步展示滤波器如何跟踪路面突变。
    animation_figure, animation_axis = plt.subplots(figsize=(9, 4.8))
    animation_axis.plot(time, mu_true, color="black", linewidth=2, label="真实 μ")
    estimated_line, = animation_axis.plot([], [], color="#f57c00", linewidth=2, label="KF 估计 μ")
    animation_axis.set_xlim(time[0], time[-1])
    animation_axis.set_ylim(0.15, 1.05)
    animation_axis.set_xlabel("时间 (s)")
    animation_axis.set_ylabel("路面附着系数 μ")
    animation_axis.set_title("路面附着系数：从干燥路面进入湿滑路面")
    animation_axis.grid(alpha=0.3)
    animation_axis.legend(loc="best")

    frame_indices = np.unique(np.linspace(1, time.size, 100, dtype=int))

    def update_animation(frame_end: int):
        estimated_line.set_data(time[:frame_end], mu_estimated[:frame_end])
        return (estimated_line,)

    animation = FuncAnimation(
        animation_figure,
        update_animation,
        frames=frame_indices,
        interval=70,
        blit=True,
    )
    animation.save(
        OUTPUT_DIR / "friction_estimation.gif",
        writer=PillowWriter(fps=14),
        dpi=105,
    )
    plt.close(animation_figure)

    return {
        "state_definition": "[vehicle_speed, road_friction_coefficient]",
        "mass_is_estimated": False,
        "friction_rmse_steady_regions": rmse_mu,
        "friction_final_true": float(mu_true[-1]),
        "friction_final_estimate": float(mu_estimated[-1]),
        "friction_final_95ci_low": float(ci_low[-1]),
        "friction_final_95ci_high": float(ci_high[-1]),
    }


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    summary = run_demo()
    with (OUTPUT_DIR / "friction_summary.json").open("w", encoding="utf-8") as file:
        json.dump(summary, file, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    assert summary["mass_is_estimated"] is False
    assert summary["friction_rmse_steady_regions"] < 0.06


if __name__ == "__main__":
    main()
