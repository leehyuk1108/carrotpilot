import { mountWindowAreaPanel } from "./panel.js";

const SETTING_NAME = "ClusterHudBlinkerWindow";

/** Where the front windows are in the driver camera's picture, under the setting that shows them on the external HUD */
export function registerWindowViewSettingsExtension(registry) {
  return registry.register({
    id: "window-view",
    matches(context) {
      return context.detailMode
        && context.detailName === SETTING_NAME
        && Boolean(context.root?.querySelector?.(`[data-setting-name="${SETTING_NAME}"]`));
    },
    mount(context) {
      const setting = context.root.querySelector(`[data-setting-name="${SETTING_NAME}"]`);
      return setting ? mountWindowAreaPanel({ setting, lifecycle: context.lifecycle }) : null;
    },
  });
}
