import { chromium } from "playwright-core";
import { execFileSync } from "node:child_process";
const executablePath =
  process.env.CHROME_BIN ??
  (process.platform === "darwin"
    ? "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
    : execFileSync("which", ["google-chrome"], { encoding: "utf8" }).trim());
export function launchChromium(args = []) {
  return chromium.launch({ executablePath, headless: true, args });
}
