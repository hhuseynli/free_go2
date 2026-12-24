import os,re
W=os.path.join(os.path.dirname(os.path.abspath(__file__)),"..",""); s=open(W+"card_dispenser/card_dispenser.ino",encoding="utf-8").read()
s=re.sub(r"#include <(WiFi|ESPmDNS|DNSServer|Preferences|esp_http_server|esp_system|ESP32Servo)\.h>.*\n","",s).replace('#include "secrets.h"','#include "secrets_test.h"')
head,body=s.split("// ---------------- Ayarlar",1); body="// ---------------- Ayarlar"+body
# what the Arduino IDE does: prototypes
pro="\n".join(m+";" for m in re.findall(r"^((?:void|bool|int|esp_err_t|const char\*) \w+\([^)]*\)) \{",body,re.M))
i=body.index("void setLed(")
open(W+"test/sketch.inc","w").write(head+body[:i]+pro+"\n"+body[i:])
open(W+"test/secrets_test.h","w").write('#define WIFI_SSID "office"\n#define WIFI_PASS "officepass"\n#define AP_PASS "testtest1"\n')
