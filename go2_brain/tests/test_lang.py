"""The app in Azerbaijani: every text of its own has a translation, and texts put together from several come out right."""
import json
import os
import re
import shutil
import subprocess
import unittest

from tests.app_words import PHONE, words

RUN = """global.window = global; global.self = global; Object.defineProperty(global, "navigator", { value: { language: process.argv[1] }, configurable: true }); global.document = {};
const fs = require("fs"); for (const f of ["az.js", "lang.js"]) (0, eval)(fs.readFileSync(process.argv[2] + "/" + f, "utf8"));
console.log(JSON.stringify(JSON.parse(fs.readFileSync(0, "utf8")).map(t => tr(t))));"""
# pieces of a sentence that is translated as a whole, words that stay, and what is never shown
PIECES = {"use strict", "AZ", "Azərbaycanca", "Escape", "Salam,", "Neo", "NEO Robots", "Wi-Fi", "Robot", "STOP", "GO", "come here", "Gets up by himself at", "Off work until", "Stays here until", "Stopped until", "Feels", "Battery", "Goes on in",
          "The dispenser has a problem (", "Sent to the charger. He starts again at", "Paused by STOP. He starts again at", "Working until", "on the map", "not sure", "m away", "He sees", "metres from his charger",
          "Paused by STOP. Tap Let him live to go on. By himself he only starts from the charger, at", "About", "seconds. He needs", "m of free space all around him.", "min ago", "Seen", "New face, seen", "The same person as the face seen",
          "This is", "Is this", "Added to", "and press Forget what he learned", "not sharp", "nothing new", "not sure enough", "no room", "Since his last start he looked at people he knows", "and learned", "new view", "new views",
          "Pictures not used:", "Only", "different photos", "He greets", "people by name", "Edit", "Looking at the pictures of", "He knows", "better now", "Let him look at", "Agreed", "Best are 3 to", "was removed",
          "photos from different days and in different light, with only this person, the face from the front. Or the person stands 1 to 1.5 m in front of Neo’s nose", "photos were used: add the others after this",
          "Forget what Neo learned about", "Neo knows", "only from the start again", "He is in", "Changing to", "did not work.", "The card dispenser went to", "is saved on Neo", "Go back to", "It is in", "Sent to", "Neo changes to",
          "with this phone.", "Neo leaves", "with this phone and open", "Send the card dispenser to", "Open"}


@unittest.skipUnless(shutil.which("node"), "no node here")
class LangTest(unittest.TestCase):
    def tr(self, texts, lang="az"):
        r = subprocess.run(["node", "-e", RUN, lang, PHONE], input=json.dumps(texts), capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr[-800:])
        return json.loads(r.stdout)

    def test_all_of_the_app(self):
        w = [t for t in words() if t not in PIECES]
        self.assertGreater(len(w), 350)
        self.assertEqual([a for a, b in zip(w, self.tr(w)) if a == b], [])

    def test_put_together(self):
        for en, az in {"Gets up by himself at 90%. Battery is low": "90% olanda özü qalxır. Batareya azdır",
                       "Off work until 10:00 tomorrow": "sabah 10:00 qədər işdə deyil",
                       "Not done: his legs are not cool enough (rear right calf 44 deg C)": "Edilmədi: ayaqları kifayət qədər soyuq deyil (arxa sağ baldır, 44 °C)",
                       "Not done: less than 0.8 m free around him": "Edilmədi: ətrafında 0.8 m-dən az boş yer var",
                       "Battery 12%: tap Charge or carry him to the charger": "Batareya 12%: «Şarj» basın və ya onu şarja aparın",
                       "2 cars on the map. The nearest is 1.4 m away": "Xəritədə 2 avtomobil. Ən yaxını 1.4 m məsafədədir"}.items():
            self.assertEqual(self.tr([en]), [az])

    def test_no_english_left_in_a_question(self):
        s = open(os.path.join(PHONE, "app.js"), encoding="utf-8").read()
        q = [t for t in re.findall(r'ask\("([^"]+)", "', s)]
        self.assertGreater(len(q), 10)
        for a, b in zip(q, self.tr(q)):
            self.assertIsNone(re.search(r"\b(the|he|Neo is|and|is|with)\b", b), (a, b))

    def test_unknown_and_english_stay(self):
        t = ["Something nobody translated of 3 things", "Ayla", "12:30", ""]
        self.assertEqual(self.tr(t), t)
        self.assertEqual(self.tr(["Charging", "Announce"], "en"), ["Charging", "Announce"])

    def test_one_each(self):
        k = [l.split(" | ")[0] for l in open(os.path.join(PHONE, "az.js"), encoding="utf-8") if " | " in l and not l.startswith("//")]
        self.assertEqual(len(k), len(set(k)))
        for l in open(os.path.join(PHONE, "az.js"), encoding="utf-8"):
            if " | " in l and not l.startswith("//"):
                a, b = l.split(" | ")
                self.assertEqual(len(re.findall(r"\{#?\}", a)), len(re.findall(r"\{#?\}", b)), l)


if __name__ == "__main__":
    unittest.main()
