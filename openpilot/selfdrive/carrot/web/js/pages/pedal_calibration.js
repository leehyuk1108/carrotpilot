"use strict";

// Tools › Comma pedal › calibration, which makes the pedal firmware for this car: one thing to do at a time. The comma decides what
// comes next (server/features/pedal_calibration.py); this shows it. The pedal in the picture moves with the real one.
const PEDAL_CAL_API = "/api/pedal/calibration";
const PEDAL_CAL_LIVE_MS = 250;
const PEDAL_CAL_WAIT_MS = 1000;

const PEDAL_CAL_GROUPS = [["prepare", 5], ["stock", 3], ["connect", 4], ["raw", 3], ["write", 1], ["check", 4]];
const PEDAL_CAL_RESTORE = [["connect", 1], ["write", 1], ["check", 4]];  // what was made before, put back
const PEDAL_CAL_SCENES = { intro: "intro", power: "power", power_stock: "power", power_pedal: "power", off: "off", off_pedal: "off", unplug: "unplug", direct: "direct", refit: "refit",
  measure: "flash", fitted: "flash", codes: "codes", done: "done" };
const PEDAL_CAL_STUCK = ["backup", "absent", "pedal_absent", "refused", "bootloader", "rejected", "silent", "gone", "unexpected"];  // the pedal does not do it
const PEDAL_CAL_PLUGS = ["car", "pedal", "box"];  // the three to take off, numbered in the picture
const PEDAL_CAL_AWAY = { off: "unplug", unplug: "unplug", direct: "unplug", off_pedal: "refit", refit: "refit" };  // a comma without power of its own goes off here
const PEDAL_CAL_LOST = 3;  // answers in a row that did not come
const PEDAL_CAL_ANSWER_MS = 4000;
const PEDAL_CAL_TARGETS = { rest: 0, half: 0.5, full: 1 };

/* SF Symbols, medium at 100 pt: name: [width, height, outline] (AppKit, NSSymbolImageRep.outlinePath). */
const PEDAL_CAL_SF = {
  "1.circle.fill": [201.7, 201.6, "M100.8 201.6C156.5 201.6 201.7 156.4 201.7 100.8C201.7 45.2 156.5 0 100.8 0C45.2 0 0 45.2 0 100.8C0 156.4 45.2 201.6 100.8 201.6ZM106.8 148.8C100.7 148.8 97 145 97 138.1L97 73.1L96.4 73.1L84.2 81.1C81.6 82.9 80.4 83.1 78.7 83.1C74.8 83.1 72 79.8 72 76.1C72 72.9 73.1 71.1 75.9 69.1L93.4 57.3C98.3 54 101.5 52.8 105.9 52.8C112.5 52.8 116.7 56.9 116.7 63.6L116.7 138.1C116.7 145 113 148.8 106.8 148.8Z"],
  "2.circle.fill": [201.7, 201.6, "M100.8 201.6C156.5 201.6 201.7 156.4 201.7 100.8C201.7 45.2 156.5 0 100.8 0C45.2 0 0 45.2 0 100.8C0 156.4 45.2 201.6 100.8 201.6ZM77.9 146.5C72.7 146.5 69.4 143.4 69.4 138.7C69.4 136.1 70.4 133.7 73 131.1L103.8 99.2C110 93 115.5 87.2 115.5 80.5C115.5 73.1 109.9 68.2 101.4 68.2C92.7 68.2 88 74 85.3 79.5C83.4 82.5 81.3 84.9 77.1 84.9C72.3 84.9 69 82 69 77.4C69 75.8 69.2 74.5 69.8 72.9C73.2 61.4 86.2 52.8 101.2 52.8C120.5 52.8 133.4 63.3 133.4 78.9C133.4 89.9 127.3 97.9 117.7 107.5L96.4 130L96.4 130.7L129.4 130.7C134.4 130.7 137.8 133.6 137.8 138.6C137.8 143.4 134.4 146.5 129.4 146.5Z"],
  "3.circle.fill": [201.7, 201.6, "M100.8 201.6C156.5 201.6 201.7 156.4 201.7 100.8C201.7 45.2 156.5 0 100.8 0C45.2 0 0 45.2 0 100.8C0 156.4 45.2 201.6 100.8 201.6ZM101.3 148.8C84.4 148.8 70.9 141 67.7 129.5C67.4 128 67.2 126.9 67.2 125.3C67.2 120.5 70.6 117.3 75.5 117.3C79.4 117.3 81.8 119.1 83.6 122.7C86.1 129.1 91.6 133.7 101.6 133.7C112.1 133.7 119 128.4 119 120.5C119 112.4 112.1 106.9 101.8 106.9L96 106.9C91.5 106.9 88.3 103.9 88.3 99.6C88.3 95.1 91.4 92.2 96 92.2L101.4 92.2C110 92.2 116.3 86.8 116.3 79.3C116.3 72.2 110.7 67.8 101.7 67.8C93.3 67.8 87.5 72 85.2 78.7C83.5 82.3 81.1 84.2 77.2 84.2C72.3 84.2 69 81.1 69 76.3C69 74.7 69.1 73.5 69.4 72C72.5 60.3 85.1 52.8 102 52.8C121.1 52.8 134.4 62.9 134.4 77.3C134.4 87.5 126.6 96.7 116.6 98.1L116.6 99C128.6 100.1 137.4 109.6 137.4 121.3C137.4 137.6 123.6 148.8 101.3 148.8Z"],
  "cable.connector": [65.6, 226.6, "M23.9 226.6L41.8 226.6L41.8 131.3L23.9 131.3ZM12.3 146.3L53.3 146.3C61.9 146.3 65.6 142.7 65.6 134.1L65.6 58.4C65.6 49.8 61.9 46 53.3 46L12.3 46C3.7 46 0 49.8 0 58.4L0 134.1C0 142.7 3.7 146.3 12.3 146.3ZM13.3 34L52.3 34L52.3 12.3C52.3 3.7 48.5 0 39.9 0L25.7 0C17 0 13.3 3.7 13.3 12.3Z"],
  "pedal.accelerator": [170.3, 212.8, "M58.7 212.8L139.1 212.8C158.6 212.8 170.2 201.2 170.2 181.9L170.3 31.1C170.3 12.4 158.1 0 139.4 0L43.7 0C16.6 0 0 16.7 0 43.8L0 60.6C0 87.3 6.3 104.4 20.8 123.3L27.5 132L27.5 181.9C27.5 201.2 39.2 212.8 58.7 212.8ZM59.7 193.7C51.8 193.7 46.6 188.7 46.6 180.9L46.6 125.5L36.1 111.6C24.3 96.2 19.1 82.5 19.1 60L19.1 44.8C19.1 29 28.9 19.1 44.7 19.1L138.4 19.1C146.2 19.1 151.2 24.2 151.2 32.1L151.1 180.9C151.1 188.7 146 193.7 138.1 193.7ZM45.2 64.9L128.5 64.9C132.3 64.9 135.4 61.8 135.4 58C135.4 54.1 132.3 51.1 128.5 51.1L45.2 51.1C41.4 51.1 38.3 54.1 38.3 58C38.3 61.8 41.4 64.9 45.2 64.9ZM54.1 100.1L128.5 100.1C132.3 100.1 135.4 97 135.4 93.2C135.4 89.4 132.3 86.3 128.5 86.3L54.1 86.3C50.2 86.3 47.2 89.4 47.2 93.2C47.2 97 50.2 100.1 54.1 100.1ZM69.2 135.2L128.5 135.2C132.3 135.2 135.4 132.1 135.4 128.3C135.4 124.5 132.3 121.4 128.5 121.4L69.2 121.4C65.4 121.4 62.3 124.5 62.3 128.3C62.3 132.1 65.4 135.2 69.2 135.2ZM69.2 170.4L128.5 170.4C132.3 170.4 135.4 167.4 135.4 163.5C135.4 159.7 132.3 156.6 128.5 156.6L69.2 156.6C65.4 156.6 62.3 159.7 62.3 163.5C62.3 167.4 65.4 170.4 69.2 170.4Z"],
  "pedal.accelerator.fill": [170.3, 212.8, "M58.7 212.8L139.1 212.8C158.6 212.8 170.2 201.2 170.2 181.9L170.3 31.1C170.3 12.4 158.1 0 139.4 0L43.7 0C16.6 0 0 16.7 0 43.8L0 60.6C0 87.3 6.3 104.4 20.8 123.3L27.5 132L27.5 181.9C27.5 201.2 39.2 212.8 58.7 212.8ZM43.6 62.3C39.6 62.3 36.4 59.1 36.4 55.2C36.4 51.1 39.6 47.8 43.6 47.8L130.2 47.8C134.1 47.8 137.4 51.1 137.4 55.2C137.4 59.1 134.1 62.3 130.2 62.3ZM52.8 99.4C48.9 99.4 45.6 96.2 45.6 92.1C45.6 88.1 48.9 84.9 52.8 84.9L130.2 84.9C134.1 84.9 137.4 88.1 137.4 92.1C137.4 96.2 134.1 99.4 130.2 99.4ZM68.5 136.2C64.5 136.2 61.3 132.9 61.3 129C61.3 125 64.5 121.7 68.5 121.7L130.2 121.7C134.1 121.7 137.4 125 137.4 129C137.4 132.9 134.1 136.2 130.2 136.2ZM68.5 173.2C64.5 173.2 61.3 170 61.3 165.9C61.3 162 64.5 158.7 68.5 158.7L130.2 158.7C134.1 158.7 137.4 162 137.4 165.9C137.4 170 134.1 173.2 130.2 173.2Z"],
  "power": [201.7, 207.6, "M100.8 207.6C156.5 207.6 201.7 162.5 201.7 106.8C201.7 76.6 188.7 51.2 170.4 34C160.4 24.3 146.3 37.8 156.5 48.1C172.2 62.8 181.8 83.5 181.8 106.8C181.8 151.5 145.6 187.8 100.8 187.8C56 187.8 19.9 151.5 19.9 106.8C19.9 83.4 29.6 62.7 45.2 48C55.5 37.6 41.5 24.5 31.4 34.1C13 51 0 77.3 0 106.8C0 162.5 45.2 207.6 100.8 207.6ZM100.8 107C106.9 107 110.8 102.8 110.8 96.5L110.8 10.6C110.8 4.3 106.9 0 100.8 0C94.9 0 90.9 4.3 90.9 10.6L90.9 96.5C90.9 102.8 94.9 107 100.8 107Z"],
  "hand.point.up.left.fill": [169.9, 185, "M124.4 180C165.5 165 179.4 130.9 163.5 87L156.9 68.8C150.8 52.2 139 44.6 129.6 48.1C127.3 48.9 126.5 50.7 127.3 52.9L130.2 60.7C131.5 64.3 130.3 66.7 128.3 67.4C126.1 68.2 123.7 67.2 122.4 63.6L120.6 58.4C116.9 48.5 108.1 44.2 99.4 47.4C95.3 48.9 94.1 51.3 95.4 54.9L99.3 65.6C100.5 69.2 99.4 71.5 97.4 72.3C95.2 73.1 92.8 72.1 91.5 68.5L87.9 58.5C83.9 47.5 75.5 44.3 66.9 47.4C63.1 48.8 61.6 51.5 62.9 54.9L70.5 76.1C71.8 79.6 70.8 82 68.7 82.7C66.4 83.6 64.1 82.4 62.8 79L37.2 8.8C34.6 1.5 28.1 -1.5 21.9 0.7C15.4 3.1 12.5 9.6 15.1 16.8L52.3 118.8C53.1 121.2 52.1 122.9 50.6 123.4C49.2 124 47.8 123.5 46 121.5L21.1 94.8C17.2 90.6 13 89.2 8.1 91C1.4 93.4 -1.4 99.7 0.7 105.7C1.5 107.8 2.6 109.5 3.7 111L35.9 151.1C62.8 184.4 93.7 191.2 124.4 180Z"],
  "cpu.fill": [198.7, 198.7, "M0 131.8C0 136.8 3.5 140.3 8.5 140.3L18.2 140.3L18.2 172.1C18.2 177.1 21.6 180.4 26.6 180.4L58.3 180.4L58.3 190.1C58.3 195.2 61.8 198.7 66.8 198.7C71.8 198.7 75.3 195.2 75.3 190.1L75.3 180.4L90.8 180.4L90.8 190.1C90.8 195.2 94.4 198.7 99.3 198.7C104.3 198.7 107.9 195.2 107.9 190.1L107.9 180.4L123.4 180.4L123.4 190.1C123.4 195.2 127 198.7 131.9 198.7C136.9 198.7 140.4 195.2 140.4 190.1L140.4 180.4L172.1 180.4C177.1 180.4 180.5 177.1 180.5 172.1L180.5 140.2L190.2 140.2C195.2 140.2 198.7 136.7 198.7 131.7C198.7 126.7 195.2 123.2 190.2 123.2L180.5 123.2L180.5 107.7L190.2 107.7C195.2 107.7 198.7 104.1 198.7 99.2C198.7 94.2 195.2 90.7 190.2 90.7L180.5 90.7L180.5 75.1L190.2 75.1C195.2 75.1 198.7 71.6 198.7 66.6C198.7 61.6 195.2 58.2 190.2 58.2L180.5 58.2L180.5 26.5C180.5 21.5 177.1 18.2 172.1 18.2L140.4 18.2L140.4 8.5C140.4 3.4 136.9 0 131.9 0C127 0 123.4 3.4 123.4 8.5L123.4 18.2L107.9 18.2L107.9 8.5C107.9 3.4 104.3 0 99.3 0C94.4 0 90.8 3.4 90.8 8.5L90.8 18.2L75.3 18.2L75.3 8.5C75.3 3.4 71.8 0 66.8 0C61.8 0 58.3 3.4 58.3 8.5L58.3 18.2L26.6 18.2C21.6 18.2 18.2 21.5 18.2 26.5L18.2 58.2L8.5 58.2C3.5 58.2 0 61.7 0 66.7C0 71.7 3.5 75.2 8.5 75.2L18.2 75.2L18.2 90.8L8.5 90.8C3.5 90.8 0 94.3 0 99.3C0 104.2 3.5 107.8 8.5 107.8L18.2 107.8L18.2 123.3L8.5 123.3C3.5 123.3 0 126.8 0 131.8ZM62.8 143.5C57.7 143.5 55.2 140.9 55.2 135.8L55.2 62.9C55.2 57.7 57.7 55.1 62.8 55.1L135.9 55.1C141 55.1 143.5 57.7 143.5 62.9L143.5 135.8C143.5 140.9 141 143.5 135.9 143.5ZM70.1 126.1C70.1 127.5 71.1 128.4 72.5 128.4L126.2 128.4C127.6 128.4 128.5 127.5 128.5 126.1L128.5 72.5C128.5 71.1 127.6 70.2 126.2 70.2L72.5 70.2C71.1 70.2 70.1 71.1 70.1 72.5Z"],
  "powerplug.fill": [244.3, 149.2, "M0 62.1L0 87.2C0 99.6 6.7 106.3 19.2 106.3L59.5 106.3C71.3 106.3 77.6 111.9 85.1 122C98.4 139.7 118.7 149.2 140.1 149.2L167.7 149.2C178.8 149.2 184.8 143.3 184.8 132.2L184.8 121.5L230 121.5C238 121.5 244.3 115.1 244.3 107.3C244.3 99.4 238 93 230 93L184.8 93L184.8 56.3L230 56.3C238 56.3 244.3 49.8 244.3 42.1C244.3 34.2 238 27.9 230 27.9L184.8 27.9L184.8 16.9C184.8 5.8 178.8 0 167.7 0L140.1 0C118.7 0 98.4 9.4 85.1 27.2C77.6 37.4 71.3 43 59.5 43L19.2 43C6.7 43 0 49.3 0 62.1Z"],
  "engine.combustion.fill": [284.3, 182, "M109 182L204.4 182C218 182 226.3 174.1 226.3 160.6L226.3 143.7C226.3 143.2 226.6 142.9 227.1 142.9L237.6 142.9C238.1 142.9 238.4 143.2 238.4 143.7L238.4 153.4C238.4 165.5 246.3 172.9 259.1 172.9L263.6 172.9C276.4 172.9 284.3 165.5 284.3 153.4L284.3 83.6C284.3 71.5 276.4 64.1 263.6 64.1L259.1 64.1C246.3 64.1 238.4 71.6 238.4 83.6L238.4 91.9C238.4 92.4 238.1 92.7 237.6 92.7L227.1 92.7C226.6 92.7 226.3 92.4 226.3 91.9L226.3 75.9C226.3 62.9 218.2 55 204.9 55L197.9 55L181.7 37.5C177.8 33.1 173.6 31.3 168.4 31.3L92.3 31.3C87.1 31.3 82.7 33.2 78.8 37.5L62.8 55L52.7 55C39.6 55 31.4 63 31.4 75.9L31.4 137.2C31.4 150.2 39.5 158.1 52.7 158.1L79.6 158.1L95.7 175.9C99.7 180.1 103.6 182 109 182ZM9.1 146.3C14.1 146.3 18.1 142.1 18.1 137.2L18.1 115.3L40.2 115.3L40.2 97.9L18.1 97.9L18.1 76C18.1 71.1 14 66.9 9.1 66.9C4.1 66.9 0 71.2 0 76L0 137.2C0 142.2 4.2 146.3 9.1 146.3ZM129.5 43.4L146.9 43.4L146.9 18.1L177.3 18.1C182.2 18.1 186.3 14 186.3 9.1C186.3 4.1 182.2 0 177.3 0L99.1 0C94 0 90 4.1 90 9.1C90 14.1 94.1 18.1 99.1 18.1L129.5 18.1Z"],
  "magnifyingglass": [192.8, 194.5, "M0 79.5C0 123.4 35.6 158.9 79.5 158.9C95.8 158.9 110.7 154 123.2 145.4L168.1 190.4C170.9 193.2 174.6 194.5 178.5 194.5C186.8 194.5 192.8 188.2 192.8 180.1C192.8 176.2 191.3 172.6 188.7 169.9L144.1 125.2C153.4 112.3 158.9 96.6 158.9 79.5C158.9 35.6 123.4 0 79.5 0C35.6 0 0 35.6 0 79.5ZM20.3 79.5C20.3 46.8 46.8 20.3 79.5 20.3C112.1 20.3 138.7 46.8 138.7 79.5C138.7 112.1 112.1 138.7 79.5 138.7C46.8 138.7 20.3 112.1 20.3 79.5Z"],
  "checkmark.circle.fill": [201.7, 201.6, "M100.8 201.6C156.5 201.6 201.7 156.4 201.7 100.8C201.7 45.2 156.5 0 100.8 0C45.2 0 0 45.2 0 100.8C0 156.4 45.2 201.6 100.8 201.6ZM90 149C86.3 149 83.3 147.4 80.5 143.9L56.6 114.8C54.8 112.6 54 110.3 54 107.9C54 102.8 57.9 98.8 63 98.8C66 98.8 68.4 99.9 70.8 103.1L89.6 126.9L130 62.4C132.1 59 134.8 57.3 137.9 57.3C142.8 57.3 147.2 60.7 147.2 65.8C147.2 68.1 146.1 70.5 144.7 72.6L99 143.8C96.8 147.2 93.6 149 90 149Z"],
  "exclamationmark.triangle.fill": [206.4, 187.4, "M27.7 187.4L178.7 187.4C195.7 187.4 206.4 175.1 206.4 159.7C206.4 155 205.1 150.1 202.5 145.6L126.9 13.9C121.6 4.7 112.5 0 103.2 0C93.8 0 84.6 4.7 79.5 13.9L3.9 145.6C1.2 150.2 0 155 0 159.7C0 175.1 10.7 187.4 27.7 187.4ZM103.2 120.5C97.5 120.5 94.2 117.2 94 111.5L92.7 62.3C92.5 56.2 96.8 52.1 103.1 52.1C109.3 52.1 113.8 56.3 113.6 62.3L112.1 111.4C111.9 117.3 108.7 120.5 103.2 120.5ZM103.2 154.1C96.7 154.1 91.2 149.3 91.2 142.9C91.2 136.5 96.6 131.7 103.2 131.7C109.8 131.7 115.1 136.5 115.1 142.9C115.1 149.4 109.8 154.1 103.2 154.1Z"],
  "arrow.down": [151.1, 185.4, "M75.6 185.4C78.5 185.4 81.3 184.2 83.5 182L147.9 117.6C150.1 115.2 151.1 112.6 151.1 109.8C151.1 103.9 146.8 99.4 140.9 99.4C137.9 99.4 135.3 100.6 133.4 102.5L111.2 124.4L75.5 164.2L39.9 124.4L17.8 102.5C15.9 100.6 13.2 99.4 10.2 99.4C4.4 99.4 0 103.9 0 109.8C0 112.6 1.1 115.2 3.3 117.6L67.7 182C69.8 184.2 72.7 185.4 75.6 185.4ZM75.6 173.6C81.2 173.6 85 169.7 85 163.9L86.3 132.1L86.3 10.8C86.3 4.4 81.9 0 75.6 0C69.3 0 64.9 4.4 64.9 10.8L64.9 132.1L66.1 163.9C66.1 169.7 69.9 173.6 75.6 173.6Z"],
  "arrow.up": [151.1, 185.4, "M10.2 86C13.2 86 15.9 84.8 17.8 82.9L39.9 61L75.5 21.2L111.2 61L133.4 82.9C135.3 84.8 137.9 86 140.9 86C146.8 86 151.1 81.6 151.1 75.6C151.1 72.8 150.1 70.2 147.9 67.9L83.5 3.5C81.3 1.3 78.5 0 75.6 0C72.7 0 69.8 1.3 67.7 3.5L3.3 67.9C1.1 70.2 0 72.8 0 75.6C0 81.6 4.4 86 10.2 86ZM75.6 185.4C81.9 185.4 86.3 181 86.3 174.6L86.3 53.3L85 21.5C85 15.8 81.2 11.9 75.6 11.9C69.9 11.9 66.1 15.8 66.1 21.5L64.9 53.3L64.9 174.6C64.9 181 69.3 185.4 75.6 185.4Z"],
  "arrowtriangle.right.fill": [160.5, 156.4, "M13.4 156.4C17.5 156.4 20.9 154.7 25.4 152.4L148.6 92.8C157.3 88.6 160.5 84.2 160.5 78.2C160.5 72.2 157.3 67.8 148.6 63.6L25.4 4C20.8 1.7 17.4 0 13.3 0C5.5 0 0 6 0 15.5L0.1 140.8C0.1 150.3 5.6 156.4 13.4 156.4Z"],
};

function pedalCalSymbol(name, x, y, height, className = "") {
  const [width, tall, outline] = PEDAL_CAL_SF[name];
  const scale = height / tall;
  return `<g class="${className}"><path transform="translate(${(x - width * scale / 2).toFixed(1)} ${(y - height / 2).toFixed(1)}) scale(${scale.toFixed(3)})" d="${outline}" /></g>`;
}

/* 240 × 240, moved by css/pages/pedal_calibration.css. The comma pedal is the chip, the cable below it goes to the harness box. */
const PEDAL_CAL_START = `<circle class="pc-disc" cx="120" cy="112" r="68" /><circle class="pc-hold" cx="120" cy="112" r="68" pathLength="100" />
    <g class="pc-button"><circle class="pc-body" cx="120" cy="112" r="53" />${pedalCalSymbol("power", 120, 110, 48, "pc-lamp")}</g>${pedalCalSymbol("hand.point.up.left.fill", 165, 172, 66, "pc-finger")}`;
const PEDAL_CAL_INLINE = `<g class="pc-one">${pedalCalSymbol("powerplug.fill", 47, 104, 34)}</g><g class="pc-two">${pedalCalSymbol("pedal.accelerator.fill", 188, 104, 60)}</g>
    <g class="pc-three">${pedalCalSymbol("cable.connector", 117, 172, 56)}</g>${pedalCalSymbol("cpu.fill", 117, 104, 52, "pc-chip pc-accent")}
    ${pedalCalSymbol("1.circle.fill", 78, 62, 25, "pc-mark pc-mark--1 pc-accent")}${pedalCalSymbol("2.circle.fill", 156, 62, 25, "pc-mark pc-mark--2 pc-accent")}${pedalCalSymbol("3.circle.fill", 150, 162, 25, "pc-mark pc-mark--3 pc-accent")}`;
const PEDAL_CAL_SVG = {
  intro: `<circle class="pc-wave" cx="120" cy="120" r="58" /><circle class="pc-wave pc-wave--late" cx="120" cy="120" r="58" /><circle class="pc-disc" cx="120" cy="120" r="58" />
    ${pedalCalSymbol("pedal.accelerator.fill", 120, 120, 66, "pc-tread pc-accent")}`,
  power: PEDAL_CAL_START,
  off: PEDAL_CAL_START,
  unplug: PEDAL_CAL_INLINE,
  refit: PEDAL_CAL_INLINE,
  direct: `${pedalCalSymbol("powerplug.fill", 62, 120, 42, "pc-plug")}${pedalCalSymbol("pedal.accelerator.fill", 172, 120, 78)}<circle class="pc-click" cx="137" cy="120" r="16" />`,
  pedal: `${pedalCalSymbol("arrow.down", 120, 40, 32, "pc-down pc-accent")}${pedalCalSymbol("arrow.up", 120, 40, 32, "pc-up pc-accent")}
    <g class="pc-pedal">${pedalCalSymbol("pedal.accelerator.fill", 120, 134, 128, "pc-level pc-accent")}${pedalCalSymbol("pedal.accelerator", 120, 134, 128)}</g>
    ${pedalCalSymbol("arrowtriangle.right.fill", 46, 192, 18, "pc-target pc-accent")}`,
  flash: `${pedalCalSymbol("arrow.down", 120, 46, 30, "pc-drop pc-accent")}${pedalCalSymbol("cpu.fill", 120, 124, 88)}<text class="pc-percent" x="120" y="200"></text>`,
  codes: `${pedalCalSymbol("engine.combustion.fill", 120, 118, 84)}${pedalCalSymbol("magnifyingglass", 128, 126, 78, "pc-lens")}`,
  done: `<circle class="pc-wave" cx="120" cy="120" r="58" />${pedalCalSymbol("checkmark.circle.fill", 120, 120, 118, "pc-pop pc-accent")}`,
};

const pedalCal = { value: null, timer: null, loading: false, acting: false, failure: "", asked: null, passed: null, writing: false, posting: null, round: 0, scene: "", step: "", lost: 0 };
const pedalCalNode = (id) => document.getElementById(id);

function pedalCalText(key, fallback = "", vars = null) {
  return getUIText(`pedal_cal_${key}`, fallback, vars);
}

function pedalCalReason(code, vars) {
  return pedalCalText(`error_${code}`, "", vars) || getUIText(`pedal_error_${code}`, "") || getUIText("pedal_error_unexpected", "Something went wrong");
}

/* Everything the popup says and offers for one answer of the comma. */
function pedalCalView(value, failure = "", lost = false) {
  const { step, error, confirm, busy, phase, count, hint, codes } = value;
  const place = step.split("_").at(-1);
  const pressing = place in PEDAL_CAL_TARGETS;
  const words = pressing ? place : step === "power_pedal" && value.restore ? "power" : step.replace("off_pedal", "off");
  const checking = step.startsWith("check_") ? "check_" : "";
  const view = { scene: pressing ? "pedal" : PEDAL_CAL_SCENES[step] || "intro", target: PEDAL_CAL_TARGETS[place] ?? 0, press: (value.press || 0) / 100,
    title: pedalCalText(`${words}_title`), text: pedalCalText(`${checking}${words}_text`), note: "", list: [], numbered: false, kind: busy ? "busy" : "ready",
    arc: null, percent: null, next: "", action: "next", restart: false, lift: place === "rest" || phase === "release" };
  if (lost && PEDAL_CAL_AWAY[step] && !error) {   // the rest of what has to be done, if the car took the comma along
    view.scene = PEDAL_CAL_AWAY[step];
    view.kind = "ready";
    view.title = pedalCalText("away_title");
    view.text = pedalCalText("away_text");
    view.numbered = true;
    view.list = [...PEDAL_CAL_PLUGS.map((key) => pedalCalText(`${view.scene}_${key}`)), ...(view.scene === "unplug" ? [pedalCalText("direct_title")] : []), pedalCalText("away_power")];
    return view;
  }
  const back = step === "power_pedal" && value.restore;
  const write = step === "measure" || back;   // its button flashes
  const erase = back ? pedalCalText("restore_erase", "", { date: pedalDate(value.restore) }) : write ? pedalCalText(`measure_${value.back || "text"}`) : "";
  const asked = pedalCal.asked?.[0];
  if (failure && !busy && asked !== "yes") {   // what was asked for did not even begin: only that is asked for again, or nothing
    const again = asked === "write";
    view.kind = "error";
    view.title = pedalCalText("stopped_title");
    view.text = pedalCalReason(failure);
    view.note = again ? erase : "";
    view.next = pedalCalText(failure === "backup" ? "close" : again ? "write_again" : "check_again");
    view.action = failure === "backup" ? "close" : "retry";
    return view;
  }
  if (step === "intro") {
    view.next = pedalCalText("start");
    view.list = ["scanner", "time", "write", "check", "untried"].map((key) => pedalCalText(`intro_${key}`));
    view.action = value.scanner ? "start" : "";
    if (!value.scanner) { view.kind = "error"; view.note = pedalCalReason("no_scanner"); }
    return view;
  }
  if (step === "done") {
    view.kind = "good";
    view.arc = 1;
    const volts = (steps) => (steps * 5 / 255).toFixed(2);
    const { stock, check } = value.result || {};
    if (stock && check) view.list = ["rest", "full"].map((key) => pedalCalText(`done_${key}`, "", { stock: volts(stock[key].high), now: volts(check[key].high) }));
    if (codes?.length) view.note = pedalCalText("done_codes", "", { codes: codes.join(", ") });
    view.next = pedalCalText("close");
    view.action = "close";
    return view;
  }
  if (/_(full|half)$/.test(step) && busy) {
    if (phase === "release") view.title = pedalCalText("release_title"), view.text = pedalCalText("release_text");
    else if (count) view.title = pedalCalText("full_more_title"), view.text = pedalCalText("full_more_text");
  }
  if (busy) {
    if (pressing) view.arc = value.progress ?? 0;
    else if (phase === "flash") {
      view.percent = value.percent;
      view.arc = value.percent == null ? null : value.percent / 100;
      view.title = pedalCalText("flash_title");
      view.text = pedalCalText("flash_text");
    }
    view.note = hint && !view.lift ? pedalCalText(`hint_${hint}`) : pressing ? "" : pedalCalText(`phase_${phase || "car"}`);
    return view;
  }
  if (back) view.text = pedalCalText("restore_text"), view.note = erase;
  else if (write) view.text = erase;
  view.next = pedalCalText(confirm ? (write ? "write" : "ready") : "again_button");
  view.action = confirm ? (write ? "write" : "next") : "again";
  view.restart = step !== "power";
  if (view.scene === "unplug" || view.scene === "refit") {
    view.numbered = true;
    view.list = PEDAL_CAL_PLUGS.map((key) => pedalCalText(`${view.scene}_${key}`));
  }
  const code = error?.code;
  if (code) {
    view.kind = "error";
    view.list = [];
    const calm = ["paused", "lost", "replaced"].includes(code);
    view.title = pedalCalText(calm ? "paused_title" : "stopped_title");
    view.text = pedalCalReason(code, { codes: (codes || []).join(", ") });
    if (calm) view.kind = "ready", view.next = pedalCalText("go_on");
    else if (code === "codes_other" || code === "codes_back") {
      if (code === "codes_other") view.kind = "ready";  // only a question
      view.title = pedalCalText("codes_found");
      view.next = pedalCalText("clear");
      view.action = "clear";
    } else if (["same", "same_back", "replug"].includes(code)) {   // only a question too
      view.kind = "ready";
      view.title = pedalCalText(`${code}_title`);
      view.next = pedalCalText(`${code}_yes`);
      if (code === "replug") view.action = "yes";
    } else if (code === "new_pedal") {   // nothing went wrong
      view.kind = "ready";
      view.title = pedalCalText("new_pedal_title");
      view.next = pedalCalText("new_pedal_yes");
    } else if (confirm) view.next = pedalCalText(write ? "write_again" : "check_again"), view.note = error.again ? "" : erase;
    if (error.again) view.action = "again";
    if (value.touched && PEDAL_CAL_STUCK.includes(code)) view.note = [pedalCalText("way_out"), view.note].filter(Boolean).join("\n\n");   // its own firmware is gone
  }
  if (failure) view.note = pedalCalReason(failure);   // the question stays
  return view;
}

function pedalCalBar(index, total, groups) {
  const bar = pedalCalNode("pedalCalBar");
  if (bar.children.length !== total) {
    const ends = new Set();
    groups.reduce((sum, [, size]) => { ends.add(sum + size); return sum + size; }, 0);
    bar.replaceChildren(...Array.from({ length: total }, (_, number) => {
      const part = document.createElement("i");
      if (ends.has(number + 1) && number + 1 < total) part.className = "pedal-cal__end";
      return part;
    }));
  }
  Array.from(bar.children).forEach((part, number) => { part.dataset.state = number + 1 < index ? "done" : number + 1 === index ? "now" : ""; });
  bar.setAttribute("aria-valuemax", String(total));
  bar.setAttribute("aria-valuenow", String(index));
}

function pedalCalGroup(index, groups) {
  let sum = 0;
  return groups.find(([, size]) => (sum += size) >= index)?.[0];
}

function renderPedalCal() {
  const { value, failure } = pedalCal;
  const dialog = pedalCalNode("pedalCal");
  if (!dialog?.open || !value) return;
  const acting = pedalCal.acting || pedalCal.passed === value.turn;   // the comma took it: what is shown is from before
  const lost = pedalCal.lost >= PEDAL_CAL_LOST;
  const view = pedalCalView(value, failure, lost);
  const { step, total } = value;
  const groups = value.restore ? PEDAL_CAL_RESTORE : PEDAL_CAL_GROUPS;
  const index = step === "done" ? total : value.index;
  dialog.dataset.kind = view.kind;
  pedalCalNode("pedalCalGroup").textContent = index ? pedalCalText(`group_${pedalCalGroup(index, groups)}`) : pedalCalText("name");
  pedalCalNode("pedalCalCount").textContent = index ? pedalCalText("count", "{index} / {total}", { index, total }) : "";
  pedalCalBar(step === "done" ? total + 1 : index, total, groups);

  const scene = pedalCalNode("pedalCalScene");
  if (pedalCal.scene !== view.scene) {
    pedalCal.scene = view.scene;
    scene.dataset.scene = view.scene;
    scene.innerHTML = `<svg viewBox="0 0 240 240">${PEDAL_CAL_SVG[view.scene]}${pedalCalSymbol("exclamationmark.triangle.fill", 190, 190, 40, "pc-badge pc-accent")}</svg>`;
  }
  scene.dataset.move = view.kind !== "busy" ? "" : view.lift ? (view.press > 0.05 || value.hint ? "up" : "") : view.press < view.target * 0.6 ? "down" : view.press > view.target + 0.2 ? "up" : "";
  scene.dataset.target = view.lift ? "" : String(view.target);
  scene.style.setProperty("--press", String(view.press));
  scene.style.setProperty("--target", String(view.target));
  const percent = scene.querySelector?.(".pc-percent");
  if (percent) percent.textContent = view.percent == null ? "" : `${view.percent}%`;
  const ring = pedalCalNode("pedalCalRing");
  ring.dataset.busy = String(view.kind === "busy" && view.arc == null);
  ring.style.setProperty("--arc", String(Math.round(100 * (view.arc ?? 0))));

  pedalCalNode("pedalCalTitle").textContent = view.title;
  pedalCalNode("pedalCalText").textContent = view.text;
  pedalCalNode("pedalCalNote").textContent = lost && (!PEDAL_CAL_AWAY[step] || value.error) ? pedalCalText("lost") : view.note;
  const warn = pedalCalNode("pedalCalWarn");
  const flashes = ["measure", "fitted"].includes(step) || step === "power_pedal" && value.restore;
  const touched = value.touched || pedalCal.writing || flashes && value.busy;   // it may have begun
  warn.hidden = !touched;
  warn.textContent = touched ? pedalCalText("warn") : "";
  const list = pedalCalNode("pedalCalList");
  const lines = view.list.join("\n");
  list.hidden = !lines;
  list.dataset.numbered = String(view.numbered);
  if (list.dataset.lines !== lines) {
    list.dataset.lines = lines;
    list.replaceChildren(...view.list.map((line) => pedalElement("li", "", line)));
  }
  const next = pedalCalNode("btnPedalCalNext");
  next.hidden = !view.next;
  next.textContent = view.next;
  const write = view.action === "write" || view.action === "retry" && pedalCal.asked[0] === "write";
  next.disabled = acting || !view.action || lost && write;   // what it erases is not said now
  next.onclick = () => view.action === "close" ? dialog.close() : view.action === "retry" ? actPedalCal(...pedalCal.asked) : actPedalCal(view.action);
  const restart = pedalCalNode("btnPedalCalRestart");
  restart.hidden = !view.restart;
  restart.textContent = pedalCalText("restart");
  restart.disabled = acting;
  restart.onclick = () => actPedalCal("start");
  const part = `${step} ${value.phase === "release"} ${value.count || 0}`;
  if (pedalCal.step !== part) {
    if (pedalCal.step && value.index > 3) navigator.vibrate?.(60);  // eyes are on the pedal, not here
    pedalCal.step = part;
  }
}

/* What it is doing, null when nobody can tell. */
async function askPedalCal() {
  const value = await pedalCalAnswer(getJson(PEDAL_CAL_API)).catch(() => null);
  return typeof value?.step === "string" && Number.isInteger(value.turn) ? value : null;
}

/* A comma that lost its power does not even refuse. */
function pedalCalAnswer(answer) {
  return Promise.race([answer, new Promise((_, reject) => setTimeout(() => reject(new Error("no answer")), PEDAL_CAL_ANSWER_MS))]);
}

async function refreshPedalCal() {
  clearTimeout(pedalCal.timer);
  const dialog = pedalCalNode("pedalCal");
  if (!dialog?.open || pedalCal.loading) return;
  pedalCal.loading = true;
  const { round } = pedalCal;
  const value = await askPedalCal();
  if (round !== pedalCal.round) return;   // it was opened again or something was pressed meanwhile: that is how it was before
  pedalCal.loading = false;
  if (!value) pedalCal.lost += 1;
  else {
    if (value.turn !== pedalCal.value.turn) pedalCal.failure = "", pedalCal.asked = null;   // it went on, and that button with it
    // Asked before the flash was, or on its way since then, the comma does not say what became of it.
    Object.assign(pedalCal, { value, lost: 0, writing: pedalCal.writing && (pedalCal.acting || pedalCal.passed === value.turn) });
  }
  renderPedalCal();
  if (dialog.open) pedalCal.timer = setTimeout(refreshPedalCal, pedalCal.value?.busy ? PEDAL_CAL_LIVE_MS : PEDAL_CAL_WAIT_MS);
}

async function actPedalCal(action, more = {}, turn = pedalCal.value.turn) {
  if (pedalCal.acting) return;
  const asked = [action, more, turn];   // for the page that is shown now, however late the answer is
  const round = pedalCal.round + 1;
  let failure = "";
  let unsure = false;
  let begun = false;
  let answered;
  if (action === "write") pedalCal.writing = true;   // until the comma says what became of it
  Object.assign(pedalCal, { acting: true, failure, asked, loading: false, round, posting: new Promise((resolve) => { answered = resolve; }) });
  renderPedalCal();
  try {
    const answer = await pedalCalAnswer(requestJson(PEDAL_CAL_API, { method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": pedalCal.value.csrf }, body: JSON.stringify({ action, turn, ...more }) }));
    begun = answer?.ok === true;
    if (begun) pedalCal.passed = turn;
  } catch (error) {
    const code = error.payload?.code || "unexpected";
    begun = ["running", "backup", "storage"].includes(code);   // refused: it can be pressed again, and what was chosen still is
    unsure = !error.payload || code === "step";   // nobody answered, or it went on meanwhile: the next look shows it
    if (!unsure && pedalCal.asked === asked) failure = code;
    if (action === "write" && error.payload?.code && error.payload.code !== "step") pedalCal.writing = false;   // refused, and so were those before
  }
  pedalCal.acting = false;
  answered();
  if (round !== pedalCal.round) return;   // it is being opened again
  Object.assign(pedalCal, { failure, loading: false, round: round + 1 });
  if (!begun && action === "restore" && pedalCalNode("pedalCal").open) {   // what it shows may not be what was chosen
    pedalCalNode("pedalCal").close();
    return pedalCalUnsure();
  }
  renderPedalCal();
  refreshPedalCal();
}

function pedalCalUnsure() {
  return appAlert(pedalText("kept_unsure", "It may not have begun. Choose the firmware to put back again."), { title: pedalText("kept_restore", "Put back") });
}

/* Whether it opened, null when the comma did not answer. Of two presses only the later one does. */
async function openPedalCal() {
  const dialog = pedalCalNode("pedalCal");
  const round = pedalCal.round + 1;
  Object.assign(pedalCal, { failure: "", asked: null, passed: null, loading: false, round, step: "", lost: 0 });
  if (pedalCal.acting) await pedalCal.posting;   // what was pressed before counts first
  const value = await askPedalCal();
  if (round !== pedalCal.round) return false;
  if (!value) return null;
  pedalCal.writing = false;
  pedalCal.value = value.step === "done" ? { ...value, step: "intro", index: 0 } : value;
  dialog.showModal();
  renderPedalCal();
  if (pedalCal.value.step !== "intro") refreshPedalCal();
  return true;
}

async function restorePedalCal(kept, date) {
  const lines = [pedalText("kept_confirm", "Flashes the firmware made on {date} again.", { date }), pedalErased(), pedalText("kept_steps", "Then you press the accelerator a few times to see that it still matches the car's own. Do not drive before that is done."),
    pedalText("kept_same", "Only for the pedal it was made for, in this car.")];
  if (!await appConfirm(lines.join("\n\n"), { title: pedalText("kept_restore", "Put back"), confirmLabel: pedalText("kept_restore", "Put back") })) return;
  const opened = await openPedalCal();
  if (opened) await actPedalCal("restore", { kept });
  else if (opened === null) await pedalCalUnsure();
}

function bindPedalCal() {
  const dialog = pedalCalNode("pedalCal");
  if (!dialog || !pedalCalNode("btnPedalCal")) return;
  pedalCalNode("btnPedalCal").onclick = openPedalCal;
  pedalCalNode("btnPedalCalClose").onclick = () => dialog.close();
  pedalCalNode("btnPedalCalClose").setAttribute("aria-label", pedalCalText("close", "Close"));
  dialog.addEventListener("close", () => { clearTimeout(pedalCal.timer); refreshPedal(); });
  document.addEventListener("visibilitychange", () => { if (!document.hidden) refreshPedalCal(); });
  window.addEventListener("carrot:languagechange", renderPedalCal);
}

bindPedalCal();
