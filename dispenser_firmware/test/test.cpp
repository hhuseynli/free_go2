#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cstdint>
#include <string>
#include <map>
#include <vector>
#include <algorithm>
#include <cassert>
using std::min; using std::max;
#define PROGMEM
#define constrain(a,l,h) ((a)<(l)?(l):(a)>(h)?(h):(a))
#define LOW 0
#define HIGH 1
#define INPUT 0
#define ESP_ARDUINO_VERSION_MAJOR 3
unsigned long T=0; unsigned long millis(){return T;} void delay(int ms){T+=ms;}
std::map<int,int> pins; int digitalRead(int p){return pins.count(p)?pins[p]:1;} void pinMode(int,int){} void ledcAttach(int,int,int){} void ledcWrite(int,int){}
#undef strlcpy
size_t my_strlcpy(char*d,const char*s,size_t n){size_t l=strlen(s); if(n){size_t k=l<n-1?l:n-1; memcpy(d,s,k); d[k]=0;} return l;}
#define strlcpy my_strlcpy
struct String{std::string s; String(const char*c=""):s(c){} String(std::string c):s(c){} const char*c_str()const{return s.c_str();} size_t length()const{return s.size();} bool operator==(const char*c)const{return s==c;}};
struct IPAddress{int a[4]; IPAddress(int x=0,int b=0,int c=0,int d=0){a[0]=x;a[1]=b;a[2]=c;a[3]=d;} bool operator!=(const IPAddress&o)const{return memcmp(a,o.a,sizeof a);} String toString()const{char q[20]; sprintf(q,"%d.%d.%d.%d",a[0],a[1],a[2],a[3]); return String(q);}};
struct{void begin(int){} void println(const char*){} template<class...A> void printf(const char*f,A...a){ if(getenv("V")) {std::printf("[%6lu] ",T/1000);std::printf(f,a...);} }}Serial;
typedef int SemaphoreHandle_t; int held=0; const int portMAX_DELAY=0; int xSemaphoreCreateMutex(){return 1;}
void xSemaphoreTake(int,int){assert(!held && "deadlock: Lock inside Lock"); held=1;} void xSemaphoreGive(int){held=0;}
enum{WL_DISCONNECTED,WL_CONNECTED}; enum{WIFI_STA=1,WIFI_AP_STA=3}; enum{WIFI_SCAN_RUNNING=-1,WIFI_SCAN_FAILED=-2}; enum{WIFI_AUTH_OPEN};
typedef int arduino_event_id_t; struct arduino_event_info_t{struct{int reason;}wifi_sta_disconnected;}; enum{ARDUINO_EVENT_WIFI_STA_DISCONNECTED=5};
struct W{ std::map<std::string,std::string> air; std::string s,p; unsigned long t0=0; bool want=false,ap=false; int clients=0,begins=0; unsigned long scanT=0; bool scan=false;
 bool up(){auto i=air.find(s); return want&&i!=air.end()&&i->second==p&&T-t0>3000;}
 int status(){return up()?WL_CONNECTED:WL_DISCONNECTED;} void disconnect(){want=false;} void begin(const char*a,const char*b){s=a;p=b?b:"";want=true;t0=T;begins++;}
 IPAddress localIP(){return up()?IPAddress(192,168,1,7):IPAddress();} int RSSI(){return -50;} int RSSI(int i){return -40-i;}
 void setSleep(bool){} int channel(){return 6;} template<class F> void onEvent(F f,int){arduino_event_info_t i; i.wifi_sta_disconnected.reason=0; (void)f; (void)i;} void persistent(bool){} void setHostname(const char*){} void mode(int m){ap=m==3;} void setAutoReconnect(bool){} bool config(IPAddress,IPAddress,IPAddress,IPAddress){return true;}
 void softAP(const char*,const char*){ap=true;} IPAddress softAPIP(){return IPAddress(192,168,4,1);} void softAPdisconnect(bool){ap=false;} int softAPgetStationNum(){return clients;}
 int scanNetworks(bool){scan=true;scanT=T;return -1;} int scanComplete(){return !scan?-2:T-scanT<2000?-1:(int)air.size();} void scanDelete(){scan=false;}
 String SSID(int i){auto q=air.begin(); std::advance(q,i); return String(q->first);} int encryptionType(int i){auto q=air.begin(); std::advance(q,i); return q->second.size();} } WiFi;
struct{int n=0; bool begin(const char*){n++;return true;} void end(){} void addService(const char*,const char*,int){}}MDNS;
struct DNSServer{void start(int,const char*,IPAddress){} void stop(){} void processNextRequest(){}};
std::string flash; int writes=0; unsigned bootsKept=0;
struct Preferences{void begin(const char*,bool){} void end(){} size_t getBytesLength(const char*){return flash.size();} size_t getBytes(const char*,void*d,size_t n){memcpy(d,flash.data(),n);return n;} void putBytes(const char*,const void*d,size_t n){flash.assign((const char*)d,n);writes++;} void remove(const char*){flash.clear();} unsigned getUInt(const char*,unsigned d){return bootsKept?bootsKept:d;} void putUInt(const char*,unsigned v){bootsKept=v;}};
struct Servo{std::vector<int> w; void write(int a){w.push_back(a);} void setPeriodHertz(int){} void attach(int,int,int){}}; struct ESP32PWM{static void allocateTimer(int){}};
struct{unsigned getFreeHeap(){return 1;} unsigned getMinFreeHeap(){return 1;} uint64_t getEfuseMac(){return 0xABCD00000000ull;}}ESP; int esp_reset_reason(){return 1;} void enableLoopWDT(){}
typedef int esp_err_t; typedef int httpd_err_code_t; enum{ESP_OK=0,HTTP_GET=0,HTTP_POST=1,HTTPD_404_NOT_FOUND=404,HTTPD_RESP_USE_STRLEN=-1};
struct httpd_req_t{const char*uri; size_t content_len; std::string body,query,status="200 OK",sent;};
typedef void* httpd_handle_t; struct httpd_config_t{int max_uri_handlers,max_open_sockets,recv_wait_timeout,send_wait_timeout;bool lru_purge_enable;};
#define HTTPD_DEFAULT_CONFIG() httpd_config_t()
struct httpd_uri_t{const char*uri;int method;esp_err_t(*handler)(httpd_req_t*);}; std::map<std::pair<std::string,int>,esp_err_t(*)(httpd_req_t*)> H; esp_err_t(*E404)(httpd_req_t*,int);
int httpd_start(httpd_handle_t*h,httpd_config_t*){*h=(void*)1;return 0;} int httpd_register_uri_handler(httpd_handle_t,httpd_uri_t*u){H[{u->uri,u->method}]=u->handler;return 0;} int httpd_register_err_handler(httpd_handle_t,int,esp_err_t(*f)(httpd_req_t*,int)){E404=f;return 0;}
void httpd_resp_set_status(httpd_req_t*r,const char*s){r->status=s;} void httpd_resp_set_type(httpd_req_t*,const char*){} void httpd_resp_set_hdr(httpd_req_t*,const char*,const char*){}
int httpd_resp_send(httpd_req_t*r,const char*b,long n){assert(!held && "sending while locked"); r->sent=b?(n<0?std::string(b):std::string(b,n)):""; return 0;}
int httpd_req_recv(httpd_req_t*r,char*d,size_t n){size_t k=min(n,(size_t)7); k=min(k,r->body.size()); memcpy(d,r->body.data(),k); r->body.erase(0,k); return k;}
int httpd_req_get_url_query_str(httpd_req_t*r,char*d,size_t n){if(r->query.empty()||r->query.size()>=n)return 1; strcpy(d,r->query.c_str()); return 0;}
#include "sketch.inc"
std::string ask(int m,std::string path,std::string body="",std::string*st=nullptr){httpd_req_t r; size_t q=path.find('?'); std::string u=path.substr(0,q); r.uri=u.c_str(); if(q!=std::string::npos)r.query=path.substr(q+1); r.body=body;r.content_len=body.size(); auto h=H.find({u,m}); if(h==H.end())E404(&r,404); else h->second(&r); if(st)*st=r.status; return r.sent;}
void run(double s){unsigned long e=T+s*1000; while(T<e)loop();}
bool has(std::string a,std::string b){return a.find(b)!=std::string::npos;}
#define OK(c) do{ n++; if(!(c)){bad++; std::printf("FAIL line %d: %s\n",__LINE__,#c);} }while(0)
int main(){int n=0,bad=0; std::string st;
 pins[32]=0; WiFi.air={{"office","officepass"}}; setup(); run(5);
 std::string s=ask(0,"/api/status"); OK(has(s,"\"wifi_connected\":true")&&has(s,"\"ssid\":\"office\"")&&has(s,"192.168.1.7")&&has(s,"\"cards_available\":true")); OK(!apOn); OK(WiFi.begins==1); std::printf("STATUS %s\n",s.c_str());
 // a card: same course and results as before
 s=ask(1,"/api/dispense","",&st); OK(st=="202 Accepted"&&has(s,"\"id\":1")); OK(myServo.w.back()==0); s=ask(1,"/api/dispense","",&st); OK(has(s,"busy")); s=ask(0,"/api/servo?angle=20","",&st); OK(has(s,"busy"));
 run(.5); pins[4]=0; run(1); s=ask(0,"/api/status"); OK(has(s,"\"last_result\":\"success\"")&&has(s,"\"exit_state\":\"waiting\"")&&myServo.w.back()==180);
 s=ask(1,"/api/dispense"); OK(has(s,"exit_blocked")); run(10); OK(has(ask(0,"/api/status"),"overdue")); pins[4]=1; run(1); OK(has(ask(0,"/api/status"),"\"exit_state\":\"clear\""));
 size_t w0=myServo.w.size(); ask(1,"/api/dispense"); run(4); s=ask(0,"/api/status"); OK(has(s,"dispensing")&&has(s,"\"second_push\":1")); run(4); s=ask(0,"/api/status"); OK(has(s,"no_card_out")&&has(s,"\"dispense_id\":2")&&has(s,"\"failed\":1"));
 OK(myServo.w.size()-w0==4&&myServo.w.back()==180);                 // pushed twice, never three times
 run(20); OK(myServo.w.size()-w0==4);
 // the card comes only with the second push: one card, success
 ask(1,"/api/dispense"); run(4); pins[4]=0; run(1); s=ask(0,"/api/status"); OK(has(s,"\"last_result\":\"success\"")&&has(s,"\"dispense_id\":3")&&has(s,"\"dispensed\":2")); w0=myServo.w.size(); pins[4]=1; run(5); OK(myServo.w.size()==w0&&w0%2==1);
 // something shows at the slot just when the first push ends without a card, or the last card is gone: no second push
 w0=myServo.w.size(); ask(1,"/api/dispense"); run(2); pins[32]=1; run(4); OK(has(ask(0,"/api/status"),"no_card_out")&&myServo.w.size()-w0==2); pins[32]=0; run(1); pins[4]=0; run(1); OK(has(ask(0,"/api/status"),"\"error\":\"unexpected_obstacle\"")); pins[4]=1; run(1);
 pins[32]=1; run(1); OK(has(ask(1,"/api/dispense"),"empty")); OK(has(ask(1,"/api/dispense?force=1"),"true")); run(5); pins[32]=0; run(1);
 ask(0,"/api/rgb?r=0&g=0&b=300"); OK(ledB==255&&!autoLed); ask(0,"/api/led?auto=1"); OK(autoLed); OK(has(ask(0,"/api/servo?angle=90"),":90")); ask(0,"/api/servo?angle=180");
 // router gone for 60 s: no hotspot, comes back by itself; for longer: hotspot, and still comes back
 auto keep=WiFi.air; WiFi.air.clear(); run(60); OK(!apOn&&!wifiOn); WiFi.air=keep; run(20); OK(wifiOn);
 WiFi.air.clear(); run(140); OK(apOn); OK(has(ask(0,"/generate_204","",&st),"")&&st=="302 Found"); OK(has(ask(0,"/api/nope","",&st),"not_found"));
 WiFi.air=keep; run(50); OK(wifiOn&&apOn); run(70); OK(!apOn&&wifiOn);
 // new network with odd characters; wrong password goes back
 std::string odd="Showroom \"A\" & \xC9\x99+1"; WiFi.air[odd]="p&s=s%+w rd"; ask(1,"/api/wifi/scan"); run(4); s=ask(0,"/api/wifi"); OK(has(s,"\\\"A\\\" & \xC9\x99+1")&&has(s,"\"scanning\":false")); std::printf("WIFI %s\n",s.c_str());
 std::string e="Showroom%20%22A%22%20%26%20%C9%99%2B1"; s=ask(1,"/api/wifi","ssid="+e+"&pass=wrongpass1",&st); OK(st=="202 Accepted"); run(10); OK(has(ask(0,"/api/wifi"),"trying")); run(20); s=ask(0,"/api/wifi"); OK(has(s,"failed")&&has(s,"\"connected\":true")&&has(s,"\"saved\":[\"office\"]"));
 ask(1,"/api/wifi","ssid="+e+"&pass=p%26s%3Ds%25%2Bw+rd"); run(8); s=ask(0,"/api/wifi"); OK(has(s,"\"result\":\"ok\"")&&netN==2&&!strcmp(nets[0].ssid,odd.c_str())); OK(!has(s,"p&s")); OK(form[0]==0||!has(form,"pass"));
 OK(has(ask(1,"/api/wifi","ssid=x&pass=short"),"bad_password")); OK(has(ask(1,"/api/wifi","ssid=&pass=12345678"),"bad_ssid")); OK(has(ask(1,"/api/wifi","ssid="+std::string(33,'a')),"bad_ssid"));
 // restart: the last one first
 int w=writes; memset(nets,0,sizeof nets); netN=0; wst=W_REST; everOn=false; wifiOn=false; curSsid[0]=0; WiFi.want=false; mtx=0; setup(); run(5); OK(!strcmp(curSsid,odd.c_str())); OK(writes==w);
 WiFi.air.erase(odd); run(30); OK(!strcmp(curSsid,"office"));       // moved back to the office: the older one is tried too
 OK(has(ask(1,"/api/wifi/forget","ssid="+e),"true")&&netN==1); OK(has(ask(1,"/api/wifi/forget","ssid=zz",&st),"not_found"));
 // power cut while the router is slow: it keeps trying without the hotspot for 45 s, and counts the starts
 { unsigned b0=bootsKept; auto keep2=WiFi.air; WiFi.air.clear(); T=0; netN=0; wst=W_REST; everOn=wifiOn=apOn=false; WiFi.want=false; mtx=0; setup(); run(30); OK(!apOn&&!wifiOn&&bootsKept==b0+1); WiFi.air=keep2; run(17); OK(wifiOn&&!apOn);
   WiFi.air.clear(); T=0; netN=0; wst=W_REST; everOn=wifiOn=apOn=false; WiFi.want=false; mtx=0; setup(); run(62); OK(apOn); WiFi.air=keep2; run(60); OK(wifiOn); run(70); OK(!apOn); }
 // hotspot with somebody on it: no attempts under their hands, but not for ever
 WiFi.air.clear(); run(140); OK(apOn); WiFi.clients=1; run(15); int b=WiFi.begins; run(200); OK(WiFi.begins==b); run(120); OK(WiFi.begins>b);
 // many long names never break the JSON
 for(int i=0;i<30;i++)WiFi.air[std::string(31,'"')+char('A'+i)]="x"; run(20); ask(1,"/api/wifi/scan"); run(20); s=ask(0,"/api/wifi"); OK(s.size()<1535&&s.substr(s.size()-3)=="}]}"); 
 // millis() starts over after 49.7 days
 std::printf("%d checks, %d failed\n",n,bad); return bad;}
