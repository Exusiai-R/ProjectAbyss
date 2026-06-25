import type {
  ExtensionContext,
  PanelExtensionContext,
} from "@foxglove/extension";

type SliderSpec = {
  label: string;
  parameter: string;
  min: number;
  max: number;
  step: number;
  defaultValue: number;
  integer?: boolean;
  toParameterValue?: (sliderValue: number) => number;
  toSliderValue?: (parameterValue: number) => number;
  format?: (parameterValue: number, sliderValue: number) => string;
};

type SliderControl = {
  input: HTMLInputElement;
  numberInput: HTMLInputElement;
  value: HTMLSpanElement;
  spec: SliderSpec;
};

type SliderGroup = {
  title: string;
  description: string;
  sliders: SliderSpec[];
};

const PID_DEFAULTS: Record<string, { p: number; i: number; d: number }> = {
  vx: { p: 50, i: 5, d: 0 }, // 前进/后退速度环默认增益
  vy: { p: 50, i: 5, d: 0 }, // 左右平移速度环默认增益，实机默认不启用 sway
  vyaw: { p: 20, i: 2, d: 0 }, // 手柄偏航角速度环默认增益
  z: { p: 20, i: 0, d: 15 }, // 定深环默认增益
  roll: { p: 20, i: 0, d: 5 }, // 横滚姿态环默认增益
  pitch: { p: 20, i: 0, d: 5 }, // 俯仰姿态环默认增益
  yaw: { p: 5, i: 0, d: 2 }, // 绝对偏航保持默认增益，yaw hold 关闭时不生效
};

function slider(
  label: string,
  parameter: string,
  min: number,
  max: number,
  step: number,
  defaultValue: number,
  extras: Partial<SliderSpec> = {},
): SliderSpec {
  return {
    label,
    parameter,
    min,
    max,
    step,
    defaultValue,
    ...extras,
  };
}

function pidSliders(): SliderSpec[] {
  const specs: SliderSpec[] = [];
  for (const [axis, defaults] of Object.entries(PID_DEFAULTS)) {
    specs.push(slider(`kp ${axis}`, `/pid_controller.kp_${axis}`, 0, 100, 0.5, defaults.p));
    specs.push(slider(`ki ${axis}`, `/pid_controller.ki_${axis}`, 0, 20, 0.1, defaults.i));
    specs.push(slider(`kd ${axis}`, `/pid_controller.kd_${axis}`, 0, 50, 0.1, defaults.d));
  }
  return specs;
}

function magScaleSlider(): SliderSpec {
  return slider(
    "magnetic_field_scale",
    "/abyss_udp_driver.magnetic_field_scale",
    -9,
    0,
    0.05,
    1e-6, // 磁力计单位换算默认值：uT -> Tesla
    {
      toParameterValue: (value) => 10 ** value,
      toSliderValue: (value) => Math.log10(Math.max(value, 1e-12)),
      format: (value, sliderValue) => `${value.toExponential(3)} (10^${sliderValue.toFixed(2)})`,
    },
  );
}

function pwmSliders(nodeName: string): SliderSpec[] {
  const prefix = `/${nodeName}`;
  return [
    slider("pwm_neutral", `${prefix}.pwm_neutral`, 1400, 1600, 1, 1500, { integer: true }), // 电机停转中位 PWM
    slider("pwm_min", `${prefix}.pwm_min`, 900, 1500, 1, 1100, { integer: true }), // PWM 下限
    slider("pwm_max", `${prefix}.pwm_max`, 1500, 2100, 1, 1900, { integer: true }), // PWM 上限
    slider("bldc_force_deadzone", `${prefix}.bldc_force_deadzone`, 0, 0.2, 0.005, 0.05), // 水平电机推力死区
    slider("bldc_pwm_deadband", `${prefix}.bldc_pwm_deadband`, 0, 100, 1, 25), // 水平电机 PWM 死区补偿
    slider("bldc_k", `${prefix}.bldc_k`, 0, 500, 1, 73), // 水平电机力到 PWM 系数
    slider("dc_force_deadzone", `${prefix}.dc_force_deadzone`, 0, 0.2, 0.005, 0.02), // 垂直电机推力死区
    slider("dc_pwm_deadband", `${prefix}.dc_pwm_deadband`, 0, 100, 1, 30), // 垂直电机 PWM 死区补偿
    slider("dc_k_forward", `${prefix}.dc_k_forward`, 0, 500, 1, 236), // 垂直电机正向力到 PWM 系数
    slider("dc_k_backward", `${prefix}.dc_k_backward`, 0, 500, 1, 302), // 垂直电机反向力到 PWM 系数
    slider("dc_min_force", `${prefix}.dc_min_force`, -5, -0.01, 0.01, -1.5), // 垂直电机反向力限幅
    slider("dc_max_force", `${prefix}.dc_max_force`, 0.01, 5, 0.01, 2.45), // 垂直电机正向力限幅
  ];
}

const GROUPS: SliderGroup[] = [
  {
    title: "PID",
    description: "Closed-loop gains on /pid_controller.",
    sliders: [
      ...pidSliders(),
      slider("enable_roll_control", "/pid_controller.enable_roll_control", 0, 1, 1, 1, { integer: true }), // roll 姿态环开关：1 开启，0 关闭
      slider("enable_pitch_control", "/pid_controller.enable_pitch_control", 0, 1, 1, 1, { integer: true }), // pitch 姿态环开关：1 开启，0 关闭
      slider("max_roll_torque", "/pid_controller.max_roll_torque", 0, 10, 0.1, 5), // roll 姿态环最大力矩
      slider("max_pitch_torque", "/pid_controller.max_pitch_torque", 0, 10, 0.1, 5), // pitch 姿态环最大力矩
    ],
  },
  {
    title: "Gamepad",
    description: "Deadzone, axis mapping, velocity scales, and depth stepping.",
    sliders: [
      slider("deadzone", "/abyss_gamepad_teleop.deadzone", 0, 0.5, 0.01, 0.1), // 手柄解析死区
      slider("axis_surge", "/abyss_gamepad_teleop.axis_surge", 0, 31, 1, 1, { integer: true }), // 前进/后退轴编号
      slider("axis_sway", "/abyss_gamepad_teleop.axis_sway", 0, 31, 1, 0, { integer: true }), // 左右平移轴编号
      slider("axis_yaw", "/abyss_gamepad_teleop.axis_yaw", 0, 31, 1, 3, { integer: true }), // 偏航轴编号
      slider("axis_dpad_heave", "/abyss_gamepad_teleop.axis_dpad_heave", 0, 31, 1, 7, {
        integer: true,
      }), // 十字键深度轴编号
      slider("button_claw_forward", "/abyss_gamepad_teleop.button_claw_forward", 0, 31, 1, 5, { integer: true }), // 爪子前移按钮，默认 RB
      slider("button_claw_backward", "/abyss_gamepad_teleop.button_claw_backward", 0, 31, 1, 4, { integer: true }), // 爪子后移按钮，默认 LB
      slider("button_claw_open", "/abyss_gamepad_teleop.button_claw_open", 0, 31, 1, 3, { integer: true }), // 爪子张开按钮，默认 Y
      slider("button_claw_close", "/abyss_gamepad_teleop.button_claw_close", 0, 31, 1, 1, { integer: true }), // 爪子闭合按钮，默认 B
      slider("claw_pwm_neutral", "/abyss_gamepad_teleop.claw_pwm_neutral", 500, 2500, 1, 1500, { integer: true }), // 爪子舵机中位 PWM
      slider("claw_pwm_min", "/abyss_gamepad_teleop.claw_pwm_min", 500, 2500, 1, 500, { integer: true }), // 爪子舵机 PWM 下限
      slider("claw_pwm_max", "/abyss_gamepad_teleop.claw_pwm_max", 500, 2500, 1, 2500, { integer: true }), // 爪子舵机 PWM 上限
      slider("claw_pwm_step", "/abyss_gamepad_teleop.claw_pwm_step", 1, 200, 1, 30, { integer: true }), // 爪子每周期 PWM 微调步长
      slider("surge_scale", "/abyss_gamepad_teleop.surge_scale", 0, 3, 0.05, 1), // 前进速度比例
      slider("sway_scale", "/abyss_gamepad_teleop.sway_scale", 0, 3, 0.05, 1), // 左右平移速度比例
      slider("yaw_rate_scale", "/abyss_gamepad_teleop.yaw_rate_scale", 0, 3, 0.05, 1.5), // 偏航角速度比例
      slider("depth_step", "/abyss_gamepad_teleop.depth_step", 0.05, 1, 0.05, 0.2), // 目标深度步长
      slider("depth_surface_limit", "/abyss_gamepad_teleop.depth_surface_limit", -5, 5, 0.05, 0), // 目标深度上限
      slider("depth_floor_limit", "/abyss_gamepad_teleop.depth_floor_limit", -50, 0, 0.1, -20), // 目标深度下限
      slider(
        "debug_input_log_threshold",
        "/abyss_gamepad_teleop.debug_input_log_threshold",
        0,
        0.5,
        0.01,
        0.05,
      ), // 手柄输入日志阈值，超过该幅度才打印调试信息
    ],
  },
  {
    title: "UDP / Mag / PWM",
    description: "Real hardware UDP driver conversion and magnetometer scale.",
    sliders: [magScaleSlider(), ...pwmSliders("abyss_udp_driver")],
  },
  {
    title: "Sim PWM / Status",
    description: "Offline simulation bridge PWM conversion and deterministic status fields.",
    sliders: [
      slider("sim_temperature", "/abyss_sim_data_bridge.sim_temperature", -10, 60, 0.1, 25), // 仿真状态温度占位
      slider("sim_status", "/abyss_sim_data_bridge.sim_status", 0, 255, 1, 0, { integer: true }), // 仿真状态码占位
      slider("sim_magnetic_field_x", "/abyss_sim_data_bridge.sim_magnetic_field_x", -1, 1, 0.001, 0), // 仿真磁场 X
      slider("sim_magnetic_field_y", "/abyss_sim_data_bridge.sim_magnetic_field_y", -1, 1, 0.001, 0), // 仿真磁场 Y
      slider("sim_magnetic_field_z", "/abyss_sim_data_bridge.sim_magnetic_field_z", -1, 1, 0.001, 0), // 仿真磁场 Z
      ...pwmSliders("abyss_sim_data_bridge"),
    ],
  },
];

function clamp(value: number, min: number, max: number): number {
  return Math.min(Math.max(value, min), max);
}

function parameterAsNumber(value: unknown): number | undefined {
  return typeof value === "number" && Number.isFinite(value) ? value : undefined;
}

function parameterValueFromSlider(spec: SliderSpec, sliderValue: number): number {
  const transformed = spec.toParameterValue ? spec.toParameterValue(sliderValue) : sliderValue;
  return spec.integer ? Math.round(transformed) : transformed;
}

function sliderValueFromParameter(spec: SliderSpec, parameterValue: number): number {
  const sliderValue = spec.toSliderValue ? spec.toSliderValue(parameterValue) : parameterValue;
  return clamp(sliderValue, spec.min, spec.max);
}

function formatValue(spec: SliderSpec, sliderValue: number): string {
  const parameterValue = parameterValueFromSlider(spec, sliderValue);
  if (spec.format) {
    return spec.format(parameterValue, sliderValue);
  }
  if (spec.integer) {
    return `${Math.round(parameterValue)}`;
  }
  if (Math.abs(parameterValue) >= 100) {
    return parameterValue.toFixed(1);
  }
  if (Math.abs(parameterValue) >= 10) {
    return parameterValue.toFixed(2);
  }
  return parameterValue.toFixed(3);
}

function createElement<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  className?: string,
  text?: string,
): HTMLElementTagNameMap[K] {
  const element = document.createElement(tag);
  if (className) {
    element.className = className;
  }
  if (text !== undefined) {
    element.textContent = text;
  }
  return element;
}

function initAbyssParameterTuner(context: PanelExtensionContext): () => void {
  context.setDefaultPanelTitle("Abyss Parameter Tuner");
  context.watch("parameters");

  const root = context.panelElement;
  root.classList.add("abyss-parameter-tuner");
  root.innerHTML = "";

  const style = createElement("style");
  style.textContent = `
    .abyss-parameter-tuner {
      box-sizing: border-box;
      display: flex;
      flex-direction: column;
      gap: 8px;
      height: 100%;
      min-width: 360px;
      overflow: auto;
      padding: 10px;
      color: var(--fg-primary, #d7dce2);
      background: var(--background-primary, #121417);
      font-family: Inter, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      font-size: 12px;
    }
    .abyss-tuner-header {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
      min-height: 28px;
    }
    .abyss-tuner-title {
      font-size: 13px;
      font-weight: 700;
    }
    .abyss-tuner-status {
      overflow: hidden;
      color: var(--fg-secondary, #9aa4b2);
      text-overflow: ellipsis;
      white-space: nowrap;
    }
    .abyss-tuner-section {
      border: 1px solid var(--border-primary, #343941);
      border-radius: 6px;
      background: var(--background-secondary, #191c20);
    }
    .abyss-tuner-section summary {
      cursor: pointer;
      padding: 8px 10px;
      font-weight: 700;
    }
    .abyss-tuner-description {
      margin: -2px 10px 8px;
      color: var(--fg-secondary, #9aa4b2);
      line-height: 1.35;
    }
    .abyss-tuner-grid {
      display: grid;
      grid-template-columns: minmax(128px, 180px) minmax(120px, 1fr) 82px 96px;
      gap: 6px 8px;
      align-items: center;
      padding: 0 10px 10px;
    }
    .abyss-tuner-label {
      overflow: hidden;
      text-overflow: ellipsis;
      white-space: nowrap;
    }
    .abyss-tuner-slider {
      width: 100%;
    }
    .abyss-tuner-number {
      box-sizing: border-box;
      width: 100%;
      min-height: 24px;
      border: 1px solid var(--border-primary, #343941);
      border-radius: 4px;
      padding: 2px 5px;
      color: inherit;
      background: var(--background-primary, #121417);
      font: inherit;
    }
    .abyss-tuner-value {
      color: var(--fg-secondary, #9aa4b2);
      font-variant-numeric: tabular-nums;
      text-align: right;
    }
    @media (max-width: 720px) {
      .abyss-tuner-grid {
        grid-template-columns: minmax(96px, 150px) minmax(100px, 1fr) 74px;
      }
      .abyss-tuner-number {
        display: none;
      }
    }
  `;
  root.appendChild(style);

  const header = createElement("div", "abyss-tuner-header");
  header.appendChild(createElement("div", "abyss-tuner-title", "Abyss Parameter Tuner"));
  const status = createElement("div", "abyss-tuner-status", "Waiting for parameters...");
  header.appendChild(status);
  root.appendChild(header);

  const controls = new Map<string, SliderControl>();
  const timers = new Map<string, number>();
  let latestParameters = new Map<string, unknown>();

  function commit(spec: SliderSpec, sliderValue: number): void {
    const nextValue = parameterValueFromSlider(spec, sliderValue);
    try {
      context.setParameter(spec.parameter, nextValue);
      status.textContent = `Sent ${spec.parameter} = ${formatValue(spec, sliderValue)}`;
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      status.textContent = `Failed to set ${spec.parameter}: ${message}`;
    }
  }

  function queueCommit(spec: SliderSpec, sliderValue: number): void {
    const existingTimer = timers.get(spec.parameter);
    if (existingTimer !== undefined) {
      window.clearTimeout(existingTimer);
    }
    const timer = window.setTimeout(() => {
      timers.delete(spec.parameter);
      commit(spec, sliderValue);
    }, 80);
    timers.set(spec.parameter, timer);
  }

  function setControlDisplay(control: SliderControl, sliderValue: number): void {
    const roundedSliderValue = control.spec.integer ? Math.round(sliderValue) : sliderValue;
    const textValue = String(roundedSliderValue);
    control.input.value = textValue;
    control.numberInput.value = textValue;
    control.value.textContent = formatValue(control.spec, roundedSliderValue);
  }

  function refreshValues(): void {
    for (const control of controls.values()) {
      if (document.activeElement === control.input || document.activeElement === control.numberInput) {
        continue;
      }

      const parameterValue =
        parameterAsNumber(latestParameters.get(control.spec.parameter)) ?? control.spec.defaultValue;
      setControlDisplay(control, sliderValueFromParameter(control.spec, parameterValue));
    }
  }

  for (const group of GROUPS) {
    const details = createElement("details", "abyss-tuner-section") as HTMLDetailsElement;
    details.open = true;
    details.appendChild(createElement("summary", undefined, group.title));
    details.appendChild(createElement("div", "abyss-tuner-description", group.description));

    const grid = createElement("div", "abyss-tuner-grid");
    for (const spec of group.sliders) {
      const label = createElement("label", "abyss-tuner-label", spec.label);
      label.title = spec.parameter;

      const input = createElement("input", "abyss-tuner-slider") as HTMLInputElement;
      input.type = "range";
      input.min = String(spec.min);
      input.max = String(spec.max);
      input.step = String(spec.step);

      const numberInput = createElement("input", "abyss-tuner-number") as HTMLInputElement;
      numberInput.type = "number";
      numberInput.min = String(spec.min);
      numberInput.max = String(spec.max);
      numberInput.step = String(spec.step);

      const value = createElement("span", "abyss-tuner-value");
      const control = { input, numberInput, value, spec };
      controls.set(spec.parameter, control);

      setControlDisplay(control, sliderValueFromParameter(spec, spec.defaultValue));

      input.addEventListener("input", () => {
        const nextSliderValue = Number(input.value);
        setControlDisplay(control, nextSliderValue);
        queueCommit(spec, nextSliderValue);
      });
      input.addEventListener("change", () => {
        const existingTimer = timers.get(spec.parameter);
        if (existingTimer !== undefined) {
          window.clearTimeout(existingTimer);
          timers.delete(spec.parameter);
        }
        commit(spec, Number(input.value));
      });
      numberInput.addEventListener("change", () => {
        const nextSliderValue = clamp(Number(numberInput.value), spec.min, spec.max);
        setControlDisplay(control, nextSliderValue);
        commit(spec, nextSliderValue);
      });

      grid.appendChild(label);
      grid.appendChild(input);
      grid.appendChild(value);
      grid.appendChild(numberInput);
    }

    details.appendChild(grid);
    root.appendChild(details);
  }

  context.onRender = (renderState, done) => {
    if (renderState.parameters) {
      latestParameters = new Map(renderState.parameters);
      refreshValues();
      status.textContent = `Tracking ${latestParameters.size} parameters`;
    }
    done();
  };

  return () => {
    for (const timer of timers.values()) {
      window.clearTimeout(timer);
    }
    timers.clear();
  };
}

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "Abyss Parameter Tuner",
    initPanel: initAbyssParameterTuner,
  });
}
