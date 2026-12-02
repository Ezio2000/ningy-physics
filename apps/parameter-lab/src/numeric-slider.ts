import type { Parameter } from "@ningy/physics/configuration";
export function numericSlider(
  meta: Parameter<unknown>,
  value: number,
  label: string,
  update: (n: number) => void,
  finish?: (n: number) => void,
): HTMLInputElement | undefined {
  const range = meta.displayRange;
  if (!range || !meta.step || range[0] === range[1] || value < range[0] || value > range[1]) return;
  const slider = document.createElement("input");
  slider.type = "range";
  slider.min = String(range[0]);
  slider.max = String(range[1]);
  slider.step = String(meta.step);
  slider.value = String(value);
  slider.setAttribute("aria-label", label + "滑块");
  if (meta.recommendedRange) slider.title = "建议起点 " + meta.recommendedRange.join(" … ");
  slider.oninput = () => update(slider.valueAsNumber);
  if (finish) slider.onchange = () => finish(slider.valueAsNumber);
  return slider;
}
