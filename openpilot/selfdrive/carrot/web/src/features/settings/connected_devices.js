// Settings → Connected devices is one page: the OBD scanner, the ESP32 board and the phone for the doors together at
// its top, then a test that needs the first two, then the features (plain settings from carrot_settings.json).
import { appendSettingsItemSection } from "./dom_renderer.js";
import { mountLowCanBoard } from "./lowcan_board.js";
import { mountObdDevices } from "./obd_devices.js";
import { mountPhoneDoor } from "./phone_door.js";
import { mountSignalTest, signalTestTitle } from "./signal_test.js";

export function mountConnectedDevices(container, itemsBox, language, options = {}) {
  let test = null;
  mountObdDevices(container, language, (status, loaded) => test?.update({ obd: status, obdLoaded: loaded }));
  mountLowCanBoard(container, language, (status, loaded) => test?.update({ board: status, boardLoaded: loaded }));
  mountPhoneDoor(container, language);
  const section = appendSettingsItemSection(itemsBox, {
    kind: "category", key: "EXTERNAL_TEST", label: signalTestTitle(language), staggerIndex: 1,
  }, options);
  test = mountSignalTest(section.body, language);
}
