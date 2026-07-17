"""独立教学 Demo 2：卡尔曼滤波估计整车质量。

滤波状态仅为逆质量 theta=1/m；不包含、不估计路面附着系数。
运行后生成 outputs/mass_estimation.png 与 mass_summary.json。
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


def run_demo(seed: int = 11) -> dict[str, float]:
    """用 theta=1/m 的线性参数 KF 独立估计整车质量。"""
    rng = np.random.default_rng(seed)
    dt = 0.05
    time = np.arange(0.0, 45.0 + dt, dt)

    mass_true = 1820.0
    air_density = 1.225
    drag_area = 0.68
    rolling_coefficient = 0.012
    grade_true = 0.018 * np.sin(0.17 * time)
    traction_force_true = (
        1500.0
        + 1050.0 * np.sin(0.47 * time)
        + 520.0 * np.sign(np.sin(0.13 * time + 0.4))
    )
    traction_force_true = np.clip(traction_force_true, 150.0, 3300.0)

    velocity_true = np.empty_like(time)
    acceleration_true = np.empty_like(time)
    velocity_true[0] = 16.0
    for index in range(time.size):
        drag_force = 0.5 * air_density * drag_area * velocity_true[index] ** 2
        acceleration_true[index] = (
            (traction_force_true[index] - drag_force) / mass_true
            - G
            * (
                np.sin(grade_true[index])
                + rolling_coefficient * np.cos(grade_true[index])
            )
        )
        if index + 1 < time.size:
            velocity_true[index + 1] = max(
                3.0, velocity_true[index] + acceleration_true[index] * dt
            )

    sigma_force = 75.0
    sigma_velocity = 0.08
    sigma_acceleration = 0.055
    sigma_grade = 0.0010
    traction_force_measured = traction_force_true + rng.normal(
        0.0, sigma_force, time.size
    )
    velocity_measured = velocity_true + rng.normal(0.0, sigma_velocity, time.size)
    acceleration_measured = acceleration_true + rng.normal(
        0.0, sigma_acceleration, time.size
    )
    grade_measured = grade_true + rng.normal(0.0, sigma_grade, time.size)

    # y=phi*theta+r，theta=1/m。这里没有附着系数状态。
    drag_force_estimated = 0.5 * air_density * drag_area * velocity_measured**2
    regressor = traction_force_measured - drag_force_estimated
    transformed_measurement = acceleration_measured + G * (
        np.sin(grade_measured) + rolling_coefficient * np.cos(grade_measured)
    )

    initial_mass = 1250.0
    initial_mass_sigma = 550.0
    theta_hat = 1.0 / initial_mass
    p_var = (initial_mass_sigma / initial_mass**2) ** 2
    q_var = (2.0e-8) ** 2
    r_var = 0.105**2

    mass_estimated = np.empty(time.size)
    mass_standard_deviation = np.empty(time.size)
    normalized_innovation_squared = np.empty(time.size)
    cumulative_information = 0.0

    for index in range(time.size):
        # 1. 逆质量随机游走预测
        theta_pred = theta_hat
        p_pred = p_var + q_var

        # 2. 标量创新
        h_value = regressor[index]
        innovation = transformed_measurement[index] - h_value * theta_pred
        innovation_var = h_value * p_pred * h_value + r_var

        # 3. 标量增益与 Joseph 更新
        gain = p_pred * h_value / innovation_var
        theta_hat = theta_pred + gain * innovation
        p_var = (1.0 - gain * h_value) ** 2 * p_pred + gain**2 * r_var
        theta_hat = max(theta_hat, 1.0 / 5000.0)

        mass_estimated[index] = 1.0 / theta_hat
        mass_standard_deviation[index] = np.sqrt(p_var) / theta_hat**2
        normalized_innovation_squared[index] = innovation**2 / innovation_var
        cumulative_information += h_value**2 / r_var

    evaluation_mask = time > 10.0
    mass_rmse = float(
        np.sqrt(np.mean((mass_estimated[evaluation_mask] - mass_true) ** 2))
    )
    ci_low = mass_estimated - 1.96 * mass_standard_deviation
    ci_high = mass_estimated + 1.96 * mass_standard_deviation

    figure, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    axes[0].plot(time, traction_force_true, label="真实驱动力", linewidth=1.5)
    axes[0].plot(
        time, traction_force_measured, label="测得驱动力", linewidth=0.7, alpha=0.55
    )
    axes[0].set_ylabel("F_x (N)")
    axes[0].legend(loc="best")
    axes[0].grid(alpha=0.3)

    axes[1].axhline(mass_true, label="真实质量", color="black", linewidth=2)
    axes[1].plot(time, mass_estimated, label="KF 质量估计", linewidth=1.5)
    axes[1].fill_between(
        time, ci_low, ci_high, alpha=0.22, label="近似 95% 置信带"
    )
    axes[1].set_ylabel("m (kg)")
    axes[1].set_ylim(900.0, 2600.0)
    axes[1].legend(loc="best")
    axes[1].grid(alpha=0.3)

    axes[2].plot(time, normalized_innovation_squared, label="NIS")
    axes[2].axhline(3.841, color="red", linestyle="--", label="χ²(1) 95% 阈值")
    axes[2].set_xlabel("时间 (s)")
    axes[2].set_ylabel("ν²/S")
    axes[2].set_ylim(
        0.0, min(12.0, np.percentile(normalized_innovation_squared, 99.5))
    )
    axes[2].legend(loc="best")
    axes[2].grid(alpha=0.3)

    figure.suptitle(f"独立 Demo：整车质量估计（10 s 后 RMSE={mass_rmse:.2f} kg）")
    figure.tight_layout()
    figure.savefig(OUTPUT_DIR / "mass_estimation.png", dpi=170)
    plt.close(figure)

    # GitHub README 配套动态可视化：展示逆质量 KF 从错误初值逐步收敛。
    animation_figure, animation_axis = plt.subplots(figsize=(9, 4.8))
    animation_axis.axhline(
        mass_true, color="black", linewidth=2, label=f"真实质量 {mass_true:.0f} kg"
    )
    estimated_line, = animation_axis.plot(
        [], [], color="#1976d2", linewidth=2, label="KF 质量估计"
    )
    animation_axis.set_xlim(time[0], time[-1])
    animation_axis.set_ylim(900.0, 2400.0)
    animation_axis.set_xlabel("时间 (s)")
    animation_axis.set_ylabel("整车质量 m (kg)")
    animation_axis.set_title("整车质量参数辨识：由错误初值逐步收敛")
    animation_axis.grid(alpha=0.3)
    animation_axis.legend(loc="best")

    frame_indices = np.unique(np.linspace(1, time.size, 110, dtype=int))

    def update_animation(frame_end: int):
        estimated_line.set_data(time[:frame_end], mass_estimated[:frame_end])
        return (estimated_line,)

    animation = FuncAnimation(
        animation_figure,
        update_animation,
        frames=frame_indices,
        interval=65,
        blit=True,
    )
    animation.save(
        OUTPUT_DIR / "mass_estimation.gif",
        writer=PillowWriter(fps=15),
        dpi=105,
    )
    plt.close(animation_figure)

    return {
        "state_definition": "inverse_vehicle_mass",
        "road_friction_is_estimated": False,
        "mass_rmse_after_10s_kg": mass_rmse,
        "mass_true_kg": mass_true,
        "mass_final_estimate_kg": float(mass_estimated[-1]),
        "mass_final_95ci_low_kg": float(ci_low[-1]),
        "mass_final_95ci_high_kg": float(ci_high[-1]),
        "mass_mean_nis_after_10s": float(
            np.mean(normalized_innovation_squared[evaluation_mask])
        ),
        "mass_final_cumulative_information": float(cumulative_information),
    }


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    summary = run_demo()
    with (OUTPUT_DIR / "mass_summary.json").open("w", encoding="utf-8") as file:
        json.dump(summary, file, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    assert summary["road_friction_is_estimated"] is False
    assert abs(summary["mass_final_estimate_kg"] - summary["mass_true_kg"]) < 80.0


if __name__ == "__main__":
    main()
