// Bu faylı "secrets.h" adı ilə kopyalayın və öz məlumatlarınızı yazın. secrets.h git-ə düşmür.
#define WIFI_SSID ""          // ilk şəbəkə (2.4 GHz). Boş qalsa, dispenser dərhal hotspot açır
#define WIFI_PASS ""
#define AP_PASS   ""          // KartVerici-XXXX hotspot-unun parolu, ən azı 8 simvol
static_assert(sizeof(AP_PASS) > 8, "AP_PASS en azi 8 simvol olmalidir");
