#include "transport_esp32.h"
#include "constants_ups.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

#include <atomic>
#include <cstdio>

#ifdef USE_ESP32

namespace esphome {
namespace ups_hid {

static const char *const ESP32_USB_TAG = "ups_hid.esp32_usb";

// USB HID Class defines
#ifndef USB_CLASS_HID
#define USB_CLASS_HID 0x03
#endif

// Kontext eines synchron gefahrenen Control-Transfers.
//
// Frueher lag dieser Kontext als lokale Struktur auf dem Stack des Aufrufers und
// der Transfer wurde am Funktionsende bedingungslos freigegeben. Lief der
// xSemaphoreTake() in den Timeout, war der Transfer aber noch beim Host-Stack
// eingereiht: antwortete das Geraet verspaetet -- oder spuelte der Stack die
// Warteschlange beim Abziehen des Geraets -- lief der Completion-Callback auf
// dem usb_client_task, schrieb in einen laengst verlassenen Stackframe und gab
// ein bereits geloeschtes Semaphor.
//
// Deshalb liegt der Kontext jetzt auf dem Heap und gehoert zwei Parteien: dem
// wartenden Aufrufer und dem Callback. Wer zuletzt loslaesst, raeumt auf. Nach
// einem Timeout gibt der Aufrufer nur seine Referenz zurueck; Semaphor,
// Transfer und Kontext bleiben gueltig, bis der Callback tatsaechlich gelaufen
// ist.
struct ControlTransferCtx {
    SemaphoreHandle_t sem{nullptr};
    usb_transfer_t *transfer{nullptr};
    esp_err_t result{ESP_ERR_TIMEOUT};
    // Roher Status, wie ihn der Host-Stack gemeldet hat. Die Abbildung auf esp_err_t
    // wirft Information weg; STALL, NO_DEVICE, CANCELED und ERROR auseinanderhalten
    // zu koennen ist aber genau das, woran sich eine Erholung entscheidet. Der
    // Vorbelegungswert steht fuer "Callback ist noch nicht gelaufen".
    usb_transfer_status_t status{USB_TRANSFER_STATUS_TIMED_OUT};
    size_t actual_bytes{0};
    std::atomic<int> refs{2};  // Aufrufer + Callback
    // Zaehler der eingereihten Control-Transfers im Transport. Der Callback ist eine
    // freie Funktion und kommt sonst nicht an das Objekt heran. Der Zeiger wird vor
    // dem Submit gesetzt, weil der Callback unmittelbar danach laufen kann.
    std::atomic<int> *inflight_counter{nullptr};
};

// Haelt den In-Flight-Zaehler von *vor* dem Lesen von device_.dev_hdl bis zum Submit
// oben.
//
// Der Zaehler wurde bisher unmittelbar vor usb_host_transfer_submit_control() erhoeht.
// Das schliesst das Fenster "eingereiht, aber noch nicht gezaehlt" -- nicht aber das
// davor: zwischen der Kopie des Geraetehandles unter device_mutex_ und dem Submit
// liegen Allokation, Semaphor und Kontext, und in dieser Zeit haelt der Aufrufer
// bereits ein gueltiges Handle, waehrend der Zaehler noch 0 meldet. Der usb_client_task
// hat hoehere Prioritaet als der Loop-Task und darf dort jederzeit dazwischen; ein
// usb_host_device_close() aus der Erholungsstufe 2 saehe die Vorbedingung als erfuellt
// an, und der Aufrufer reichte den Transfer danach auf einem geschlossenen Geraet ein.
//
// Zusammen mit device_mutex_ ergibt die Klammer die Zusage, auf die sich Stufe 2
// stuetzt: wer die Sperre haelt und den Zaehler auf 0 liest, weiss, dass niemand eine
// Kopie des Handles haelt -- denn wer eine haelt, hat vor dem Nehmen derselben Sperre
// erhoeht. Wer erst danach kommt, findet nullptr vor. Der Zaehler bleibt damit eine
// obere Schranke, nur eine groessere als zuvor.
class ControlTransferReservation {
public:
    explicit ControlTransferReservation(std::atomic<int> &counter) : counter_(&counter) {
        counter_->fetch_add(1, std::memory_order_acq_rel);
    }
    ControlTransferReservation(const ControlTransferReservation &) = delete;
    ControlTransferReservation &operator=(const ControlTransferReservation &) = delete;
    ~ControlTransferReservation() {
        if (counter_ != nullptr) {
            counter_->fetch_sub(1, std::memory_order_acq_rel);
        }
    }

    // Der Transfer ist eingereiht: ab jetzt zaehlt der Completion-Callback herunter,
    // und zwar genau einmal. Wird das hier vergessen, zaehlen beide -- deshalb steht
    // der Aufruf unmittelbar hinter dem geglueckten Submit.
    void commit() { counter_ = nullptr; }

private:
    std::atomic<int> *counter_;
};

// Setzt eine Flagge beim Betreten und loescht sie auf *jedem* Ausgang.
//
// Von Hand gepflegt waere sie genau der Merker, der eines Tages auf einem neu
// hinzugekommenen Ruecksprung stehenbleibt -- und ein Merker, der stehenbleibt, ist die
// Fehlerklasse, an der diese Firmware zweimal im Feld gestorben ist. Deshalb gibt es
// keinen Pfad, auf dem man ihn vergessen kann.
class ScopedFlag {
public:
    explicit ScopedFlag(std::atomic<bool> &flag) : flag_(flag) {
        flag_.store(true, std::memory_order_release);
    }
    ScopedFlag(const ScopedFlag &) = delete;
    ScopedFlag &operator=(const ScopedFlag &) = delete;
    ~ScopedFlag() { flag_.store(false, std::memory_order_release); }

private:
    std::atomic<bool> &flag_;
};

// Bildet den rohen Transferstatus auf einen sprechenden Fehlercode ab. Frueher
// wurde jeder Status ausser COMPLETED pauschal zu ESP_FAIL eingeebnet.
static esp_err_t control_transfer_status_to_err(usb_transfer_status_t status) {
    switch (status) {
        case USB_TRANSFER_STATUS_COMPLETED:
            return ESP_OK;
        case USB_TRANSFER_STATUS_NO_DEVICE:
            return ESP_ERR_NOT_FOUND;
        case USB_TRANSFER_STATUS_STALL:
            return ESP_ERR_INVALID_RESPONSE;
        case USB_TRANSFER_STATUS_CANCELED:
            return ESP_ERR_INVALID_STATE;
        default:
            return ESP_FAIL;
    }
}

static void release_control_transfer_ctx(ControlTransferCtx *ctx) {
    if (ctx->refs.fetch_sub(1, std::memory_order_acq_rel) != 1) {
        return;
    }
    if (ctx->sem) {
        vSemaphoreDelete(ctx->sem);
    }
    if (ctx->transfer) {
        usb_host_transfer_free(ctx->transfer);
    }
    delete ctx;
}

// Gemeinsamer Completion-Callback. Das Freigeben des Transfers aus seinem
// eigenen Callback heraus ist von der USB-Host-Library ausdruecklich erlaubt.
static void control_transfer_done(usb_transfer_t *t) {
    auto *c = static_cast<ControlTransferCtx *>(t->context);
    // Hier wird nur gesetzt, nicht geloggt: der Callback laeuft im interruptnahen
    // Kontext des USB-Stacks. Geloggt wird im wartenden Aufrufer.
    c->status = t->status;
    c->result = control_transfer_status_to_err(t->status);
    c->actual_bytes = t->actual_num_bytes;
    if (c->inflight_counter) {
        c->inflight_counter->fetch_sub(1, std::memory_order_acq_rel);
    }
    xSemaphoreGive(c->sem);
    release_control_transfer_ctx(c);
}

Esp32UsbTransport::Esp32UsbTransport() {
    memset(&device_, 0, sizeof(device_));
}

Esp32UsbTransport::~Esp32UsbTransport() {
    deinitialize();
}

esp_err_t Esp32UsbTransport::initialize() {
    if (initialized_.load()) {
        return ESP_OK;
    }

    ESP_LOGI(ESP32_USB_TAG, "Initializing ESP32 USB transport");

    // Frueher lag ein lock_guard ueber der ganzen Funktion, und darunter lief ueber
    // find_and_open_device() -> open_enumerated_devices() -> handle_new_device() ein
    // zweites Nehmen derselben nicht-rekursiven Sperre. Steht beim Start bereits ein
    // Geraet enumeriert bereit, ist das ein Aufhaenger auf dem Loop-Task und damit eine
    // Watchdog-Panik -- in genau dem Zustand, gegen den diese Firmware gebaut wird.
    //
    // Bewusst kein rekursives Mutex: das haette die Frage verdeckt, welcher Abschnitt
    // eigentlich geschuetzt gehoert. Die Antwort ist device_. Deshalb steht auch
    // setup_usb_host() ausserhalb: es installiert den Host-Stack und legt die beiden
    // USB-Tasks an, fasst device_ aber nicht an. Die Sorge, ein Ereignis aus einem
    // frisch gestarteten Task koenne in eine halb angemeldete Struktur laufen, traegt
    // nicht -- usb_client_task() arbeitet erst, wenn device_.client_hdl gesetzt ist,
    // und wartet sonst in 100-ms-Schritten (siehe dessen else-Zweig); usb_lib_task()
    // kennt device_ ueberhaupt nicht.
    esp_err_t ret = setup_usb_host();
    if (ret != ESP_OK) {
        set_last_error("Failed to setup USB host: " + std::string(esp_err_to_name(ret)));
        return ret;
    }

    // Der Sperrabschnitt umfasst genau das, was device_ schreibt: das Anmelden des
    // Clients (device_.client_hdl).
    {
        std::lock_guard<std::mutex> lock(device_mutex_);

        // Register USB client for device events - connection will be asynchronous
        ret = register_usb_client();
    }

    if (ret != ESP_OK) {
        // Ausserhalb der Sperre: teardown_usb_host() haelt die USB-Tasks an, und die
        // koennen im Abbau ihrerseits device_mutex_ nehmen.
        teardown_usb_host();
        return ret;
    }

    // Kurz warten, damit sich der USB-Stack nach der Anmeldung setzt, bevor die schon
    // enumerierten Geraete abgefragt werden. Der Aufruf stand frueher in
    // register_usb_client() -- also innerhalb des Sperrabschnitts. Eine Sperre ueber
    // einer reinen Wartezeit zu halten sperrt den usb_client_task fuer 100 ms aus, ohne
    // dass irgendetwas geschuetzt waere; die Wartezeit gehoert zum Ablauf, nicht zu
    // device_.
    vTaskDelay(pdMS_TO_TICKS(100));

    // Vor dem Oeffnen gesetzt: is_connected() verlangt initialized_ && connected_, und
    // connected_ setzt handle_new_device() gleich unten. Andersherum meldete der
    // Transport nach einem sofort geglueckten Oeffnen kurzzeitig "nicht verbunden".
    initialized_ = true;

    // Ausserhalb des Sperrabschnitts, siehe oben. "Kein Geraet am Bus" ist beim Start
    // kein Fehler, sondern der Normalfall -- das Geraet meldet sich dann ueber
    // USB_HOST_CLIENT_EVENT_NEW_DEV. Der Grund steht im Klartext in
    // get_connection_reason().
    open_enumerated_devices();

    ESP_LOGI(ESP32_USB_TAG, "ESP32 USB transport initialized - waiting for USB device connection events");

    return ESP_OK;
}

esp_err_t Esp32UsbTransport::deinitialize() {
    std::lock_guard<std::mutex> lock(device_mutex_);
    
    if (!initialized_.load()) {
        return ESP_OK;
    }
    
    ESP_LOGI(ESP32_USB_TAG, "Deinitializing ESP32 USB transport");
    
    connected_ = false;
    initialized_ = false;
    
    esp_err_t ret = teardown_usb_host();
    if (ret != ESP_OK) {
        ESP_LOGW(ESP32_USB_TAG, "USB teardown had issues: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

bool Esp32UsbTransport::is_connected() const {
    return connected_.load() && initialized_.load();
}

int Esp32UsbTransport::device_count() const {
    // Hier laeuft kein einziger usb_host_*-Aufruf mehr, und das ist der Kern der
    // Sache: diese Funktion wird bei *jedem* Poll vom Loop-Task gerufen, und der ist
    // beim Task-Watchdog angemeldet (5 s, PANIC=y).
    //
    // usb_host_lib_info() ist nicht sperrfrei -- es geht ueber usbh_devs_num() und
    // nimmt dort mux_lock mit portMAX_DELAY (usbh.c:796). Und diese Sperre wird
    // andernorts ueber einen *unbegrenzten Wartepunkt* gehalten:
    // handle_epn_halt_flush() (usbh.c:523-534) nimmt sie und ruft darunter
    // hcd_pipe_command(HALT); dessen _pipe_cmd_halt() wartet in
    // _internal_pipe_event_wait() mit ulTaskNotifyTake(pdTRUE, portMAX_DELAY) auf die
    // Bestaetigung des Kanals (hcd_dwc.c:1785 -> :710-723). Bleibt die aus -- der
    // verkeilte Bus, gegen den die ganze Erholungsleiter gebaut ist --, haengt der
    // Loop-Task hier fest, der Watchdog feuert, und der daraus folgende Panik-Neustart
    // ist kein safe_reboot(): er zaehlt in keinem Budget und geht damit an der
    // Selbstbegrenzung der Erholungsstufe 4 vorbei. Genau die Bootschleife, gegen die
    // Stufe 4 gebaut ist.
    //
    // Erhoben wird der Wert deshalb im usb_client_task (refresh_device_count()); hier
    // wird nur ein Atomic gelesen.
    if (!initialized_.load()) {
        // Ohne laufende Host-Bibliothek gibt es nichts zu zaehlen. "Unbekannt", nicht
        // "null Geraete" -- das ist ein anderer Befund und darf in der Historie nicht
        // so aussehen.
        return -1;
    }

    const TickType_t stamp = device_count_stamp_.load(std::memory_order_acquire);
    if (stamp == 0) {
        return -1;  // noch nie aufgefrischt
    }
    // Ein stehengebliebener Stand ist von einem gueltigen sonst nicht zu unterscheiden.
    // Frischt der usb_client_task laenger nicht auf, haengt er selbst -- und das ist
    // eine Aussage, die nach aussen gehoert.
    if ((xTaskGetTickCount() - stamp) > pdMS_TO_TICKS(timing::DEVICE_COUNT_MAX_AGE_MS)) {
        return -1;
    }
    return device_count_cached_.load(std::memory_order_acquire);
}

void Esp32UsbTransport::refresh_device_count() {
    // Nur aus dem usb_client_task. Siehe device_count() fuer die Sperrlage.
    if (!initialized_.load()) {
        return;
    }
    usb_host_lib_info_t info{};
    esp_err_t ret = usb_host_lib_info(&info);
    if (ret != ESP_OK) {
        // Kein Stempel: ein Fehlversuch soll den letzten guten Stand nicht als frisch
        // ausgeben, aber auch keinen falschen Zahlenwert erzeugen. Faellt der Aufruf
        // dauerhaft durch, laeuft der Stempel ab und device_count() meldet -1.
        return;
    }
    device_count_cached_.store(info.num_devices, std::memory_order_release);
    // Tick 0 heisst "noch nie" -- in dem einen Tick nach dem Systemstart wuerde ein
    // echter Stempel sonst als "nie aufgefrischt" gelesen.
    const TickType_t now = xTaskGetTickCount();
    device_count_stamp_.store(now == 0 ? 1 : now, std::memory_order_release);
}

uint16_t Esp32UsbTransport::get_vendor_id() const {
    std::lock_guard<std::mutex> lock(device_mutex_);
    return device_.vendor_id;
}

uint16_t Esp32UsbTransport::get_product_id() const {
    std::lock_guard<std::mutex> lock(device_mutex_);
    return device_.product_id;
}

esp_err_t Esp32UsbTransport::hid_get_report(uint8_t report_type, uint8_t report_id, 
                                           uint8_t* data, size_t* data_len, 
                                           uint32_t timeout_ms) {
    // Der usb_client_task setzt device_.dev_hdl unter device_mutex_ auf nullptr und
    // schliesst das Geraet (handle_device_gone()). Ungesperrt gelesen koennte dieser
    // Pfad ein halb abgeraeumtes Geraet einreichen. Deshalb einmal am Anfang eine
    // Kopie ziehen und danach nur noch mit ihr arbeiten. Die Sperre darf nicht ueber
    // den xSemaphoreTake() gehalten werden -- das wuerde den usb_client_task fuer die
    // Dauer des Transfers aussperren und genau die Verklemmung erzeugen, die
    // handle_device_gone() heute vermeidet.
    // Vor der Sperre, nicht erst vor dem Submit: siehe ControlTransferReservation.
    ControlTransferReservation reservation(inflight_control_);

    usb_device_handle_t dev_hdl;
    usb_host_client_handle_t client_hdl;
    uint8_t interface_num;
    uint16_t vendor_id;
    {
        std::lock_guard<std::mutex> lock(device_mutex_);
        dev_hdl = device_.dev_hdl;
        client_hdl = device_.client_hdl;
        interface_num = device_.interface_num;
        vendor_id = device_.vendor_id;
    }
    
    if (!dev_hdl) {
        ESP_LOGE(ESP32_USB_TAG, "HID GET_REPORT: No device handle");
        return ESP_ERR_INVALID_ARG;
    }
    if (!data || !data_len || *data_len == 0) {
        ESP_LOGE(ESP32_USB_TAG, "HID GET_REPORT: Invalid parameters");
        return ESP_ERR_INVALID_ARG;
    }

    // Eaton/MGE devices hang the control transfer on a handful of report IDs;
    // the request never completes, the loop task stops feeding the task
    // watchdog and the device reboots (upstream issue #6, crash right after
    // "HID GET_REPORT: type=0x01, id=0x30"). Refuse those reports outright.
    // Scoped to the Eaton vendor ID so other vendors keep probing them.
    if (vendor_id == usb::VENDOR_ID_EATON) {
        switch (report_id) {
            case 0x16:
            case 0x30:
            case 0x31:
            case 0x40:
            case 0x50:
                ESP_LOGD(ESP32_USB_TAG, "HID GET_REPORT: report 0x%02X disabled for Eaton devices", report_id);
                return ESP_ERR_INVALID_ARG;
            default:
                break;
        }
    }

    ESP_LOGD(ESP32_USB_TAG, "HID GET_REPORT: type=0x%02X, id=0x%02X, max_len=%zu", 
             report_type, report_id, *data_len);
    
    // Use fixed buffer sizes like working implementation
    uint8_t buffer[64] = {0}; // Fixed size buffer
    size_t expected_len = std::min(*data_len, sizeof(buffer));
    
    // Create USB control transfer for HID GET_REPORT
    const uint8_t bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN | 
                                 USB_BM_REQUEST_TYPE_TYPE_CLASS | 
                                 USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    const uint8_t bRequest = 0x01; // HID GET_REPORT
    const uint16_t wValue = (report_type << 8) | report_id;
    const uint16_t wIndex = interface_num;
    const uint16_t wLength = expected_len;
    
    usb_transfer_t *transfer = nullptr;
    size_t transfer_size = sizeof(usb_setup_packet_t) + expected_len;
    esp_err_t ret = usb_host_transfer_alloc(transfer_size, 0, &transfer);
    if (ret != ESP_OK) {
        ESP_LOGE(ESP32_USB_TAG, "Failed to allocate transfer: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Setup control transfer
    transfer->device_handle = dev_hdl;
    transfer->bEndpointAddress = 0;
    transfer->num_bytes = transfer_size;
    transfer->timeout_ms = timeout_ms;
    
    // Create setup packet
    usb_setup_packet_t *setup = (usb_setup_packet_t*)transfer->data_buffer;
    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = wLength;
    
    // Use semaphore for synchronous operation
    SemaphoreHandle_t done_sem = xSemaphoreCreateBinary();
    if (!done_sem) {
        usb_host_transfer_free(transfer);
        return ESP_ERR_NO_MEM;
    }
    
    // Kontext des Transfers, geteilt mit dem Completion-Callback.
    auto *ctx = new ControlTransferCtx();
    ctx->sem = done_sem;
    ctx->transfer = transfer;
    ctx->inflight_counter = &inflight_control_;

    transfer->context = ctx;
    transfer->callback = control_transfer_done;
    
    ret = usb_host_transfer_submit_control(client_hdl, transfer);
    if (ret == ESP_OK) {
        // Ab hier zaehlt der Completion-Callback herunter -- der kann schon gelaufen
        // sein, bevor diese Zeile ausgefuehrt wird, deshalb gibt commit() den Anspruch
        // nur auf, statt selbst zu zaehlen.
        reservation.commit();
        if (xSemaphoreTake(done_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
            ret = ctx->result;
            if (ret == ESP_OK && ctx->actual_bytes > sizeof(usb_setup_packet_t)) {
                size_t data_received = ctx->actual_bytes - sizeof(usb_setup_packet_t);
                size_t copy_len = std::min(data_received, *data_len);
                memcpy(data, transfer->data_buffer + sizeof(usb_setup_packet_t), copy_len);
                *data_len = copy_len;
                
                ESP_LOGD(ESP32_USB_TAG, "HID GET_REPORT success: received %zu bytes", *data_len);
            } else if (ret != ESP_OK) {
                ESP_LOGW(ESP32_USB_TAG, "HID GET_REPORT failed: transfer status=%d (%s)",
                         static_cast<int>(ctx->status), esp_err_to_name(ret));
                *data_len = 0;
            } else {
                ESP_LOGW(ESP32_USB_TAG, "HID GET_REPORT: No data received (transfer status=%d)",
                         static_cast<int>(ctx->status));
                *data_len = 0;
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGW(ESP32_USB_TAG, "HID GET_REPORT timeout");
            ret = ESP_ERR_TIMEOUT;
            // Der Transfer bleibt eingereiht. Nicht auf data_buffer zugreifen und
            // nichts freigeben -- das erledigt der Callback ueber den Refcount.
        }
    } else {
        ESP_LOGW(ESP32_USB_TAG, "Failed to submit HID GET_REPORT: %s", esp_err_to_name(ret));
        // Nicht eingereiht -> kein Callback. Die Reservierung bleibt uncommitted und
        // wird beim Verlassen der Funktion zurueckgenommen -- genau einmal.
        // Davon unabhaengig die Callback-Referenz des Kontexts aufloesen -- eigene
        // Buchfuehrung, bleibt wie sie ist.
        release_control_transfer_ctx(ctx);
    }
    
    // Nur die eigene Referenz zurueckgeben. Nach einem Timeout haelt der noch
    // ausstehende Callback die zweite und raeumt selbst auf, wenn er laeuft.
    release_control_transfer_ctx(ctx);
    return ret;
}

esp_err_t Esp32UsbTransport::hid_set_report(uint8_t report_type, uint8_t report_id,
                                           const uint8_t* data, size_t data_len,
                                           uint32_t timeout_ms) {
    // Kopie der Handles unter Sperre -- Begruendung siehe hid_get_report().
    ControlTransferReservation reservation(inflight_control_);

    usb_device_handle_t dev_hdl;
    usb_host_client_handle_t client_hdl;
    uint8_t interface_num;
    {
        std::lock_guard<std::mutex> lock(device_mutex_);
        dev_hdl = device_.dev_hdl;
        client_hdl = device_.client_hdl;
        interface_num = device_.interface_num;
    }
    
    if (!dev_hdl) {
        ESP_LOGE(ESP32_USB_TAG, "HID SET_REPORT: No device handle");
        return ESP_ERR_INVALID_ARG;
    }
    if (!data || data_len == 0) {
        ESP_LOGE(ESP32_USB_TAG, "HID SET_REPORT: Invalid parameters");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGD(ESP32_USB_TAG, "HID SET_REPORT: type=0x%02X, id=0x%02X, len=%zu", 
             report_type, report_id, data_len);
    
    // Create USB control transfer for HID SET_REPORT
    const uint8_t bmRequestType = USB_BM_REQUEST_TYPE_DIR_OUT | 
                                 USB_BM_REQUEST_TYPE_TYPE_CLASS | 
                                 USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    const uint8_t bRequest = 0x09; // HID SET_REPORT
    const uint16_t wValue = (report_type << 8) | report_id;
    const uint16_t wIndex = interface_num;
    const uint16_t wLength = data_len;
    
    usb_transfer_t *transfer = nullptr;
    size_t transfer_size = sizeof(usb_setup_packet_t) + data_len;
    esp_err_t ret = usb_host_transfer_alloc(transfer_size, 0, &transfer);
    if (ret != ESP_OK) {
        ESP_LOGE(ESP32_USB_TAG, "Failed to allocate transfer: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Setup control transfer
    transfer->device_handle = dev_hdl;
    transfer->bEndpointAddress = 0;
    transfer->num_bytes = transfer_size;
    transfer->timeout_ms = timeout_ms;
    
    // Create setup packet
    usb_setup_packet_t *setup = (usb_setup_packet_t*)transfer->data_buffer;
    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = wLength;
    
    // Copy data to transfer buffer
    memcpy(transfer->data_buffer + sizeof(usb_setup_packet_t), data, data_len);
    
    // Use semaphore for synchronous operation
    SemaphoreHandle_t done_sem = xSemaphoreCreateBinary();
    if (!done_sem) {
        usb_host_transfer_free(transfer);
        return ESP_ERR_NO_MEM;
    }
    
    // Kontext des Transfers, geteilt mit dem Completion-Callback.
    auto *ctx = new ControlTransferCtx();
    ctx->sem = done_sem;
    ctx->transfer = transfer;
    ctx->inflight_counter = &inflight_control_;

    transfer->context = ctx;
    transfer->callback = control_transfer_done;
    
    ret = usb_host_transfer_submit_control(client_hdl, transfer);
    if (ret == ESP_OK) {
        // Ab hier zaehlt der Completion-Callback herunter -- der kann schon gelaufen
        // sein, bevor diese Zeile ausgefuehrt wird, deshalb gibt commit() den Anspruch
        // nur auf, statt selbst zu zaehlen.
        reservation.commit();
        if (xSemaphoreTake(done_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
            ret = ctx->result;
            if (ret == ESP_OK) {
                ESP_LOGD(ESP32_USB_TAG, "HID SET_REPORT success");
            } else {
                ESP_LOGW(ESP32_USB_TAG, "HID SET_REPORT failed: transfer status=%d (%s)",
                         static_cast<int>(ctx->status), esp_err_to_name(ret));
            }
        } else {
            ESP_LOGW(ESP32_USB_TAG, "HID SET_REPORT timeout");
            ret = ESP_ERR_TIMEOUT;
            // Der Transfer bleibt eingereiht. Nicht auf data_buffer zugreifen und
            // nichts freigeben -- das erledigt der Callback ueber den Refcount.
        }
    } else {
        ESP_LOGW(ESP32_USB_TAG, "Failed to submit HID SET_REPORT: %s", esp_err_to_name(ret));
        // Nicht eingereiht -> kein Callback. Die Reservierung bleibt uncommitted und
        // wird beim Verlassen der Funktion zurueckgenommen -- genau einmal.
        // Davon unabhaengig die Callback-Referenz des Kontexts aufloesen -- eigene
        // Buchfuehrung, bleibt wie sie ist.
        release_control_transfer_ctx(ctx);
    }
    
    // Nur die eigene Referenz zurueckgeben. Nach einem Timeout haelt der noch
    // ausstehende Callback die zweite und raeumt selbst auf, wenn er laeuft.
    release_control_transfer_ctx(ctx);
    return ret;
}

esp_err_t Esp32UsbTransport::get_string_descriptor(uint8_t string_index, 
                                                 std::string& result) {
    result.clear();
    
    // Kopie der Handles unter Sperre -- Begruendung siehe hid_get_report().
    ControlTransferReservation reservation(inflight_control_);

    usb_device_handle_t dev_hdl;
    usb_host_client_handle_t client_hdl;
    {
        std::lock_guard<std::mutex> lock(device_mutex_);
        dev_hdl = device_.dev_hdl;
        client_hdl = device_.client_hdl;
    }
    
    if (!dev_hdl) {
        set_last_error("USB device not ready");
        return ESP_ERR_INVALID_STATE;
    }
    
    ESP_LOGD(ESP32_USB_TAG, "USB GET_STRING_DESCRIPTOR: index=%d, language_id=0x0409", string_index);
    
    // USB string descriptors can be up to 255 bytes, but typically much smaller
    const size_t max_string_len = 255;
    const uint16_t language_id = 0x0409; // English US
    
    // USB string descriptor request parameters
    const uint8_t bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN | 
                                 USB_BM_REQUEST_TYPE_TYPE_STANDARD | 
                                 USB_BM_REQUEST_TYPE_RECIP_DEVICE;
    const uint8_t bRequest = USB_B_REQUEST_GET_DESCRIPTOR;
    const uint16_t wValue = (USB_B_DESCRIPTOR_TYPE_STRING << 8) | string_index;
    const uint16_t wIndex = language_id;
    const uint16_t wLength = max_string_len;
    
    usb_transfer_t *transfer = nullptr;
    size_t transfer_size = sizeof(usb_setup_packet_t) + max_string_len;
    esp_err_t ret = usb_host_transfer_alloc(transfer_size, 0, &transfer);
    if (ret != ESP_OK) {
        set_last_error("Failed to allocate string descriptor transfer: " + std::string(esp_err_to_name(ret)));
        return ret;
    }
    
    // Setup control transfer
    transfer->device_handle = dev_hdl;
    transfer->bEndpointAddress = 0; // Control endpoint
    transfer->num_bytes = transfer_size;
    transfer->timeout_ms = timing::USB_CONTROL_TRANSFER_TIMEOUT_MS;
    
    // Create setup packet
    usb_setup_packet_t *setup = (usb_setup_packet_t*)transfer->data_buffer;
    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = wLength;
    
    // Use semaphore for synchronous operation
    SemaphoreHandle_t done_sem = xSemaphoreCreateBinary();
    if (!done_sem) {
        usb_host_transfer_free(transfer);
        return ESP_ERR_NO_MEM;
    }
    
    // Kontext des Transfers, geteilt mit dem Completion-Callback.
    auto *ctx = new ControlTransferCtx();
    ctx->sem = done_sem;
    ctx->transfer = transfer;
    ctx->inflight_counter = &inflight_control_;

    transfer->context = ctx;
    transfer->callback = control_transfer_done;
    
    ret = usb_host_transfer_submit_control(client_hdl, transfer);
    if (ret == ESP_OK) {
        // Ab hier zaehlt der Completion-Callback herunter -- der kann schon gelaufen
        // sein, bevor diese Zeile ausgefuehrt wird, deshalb gibt commit() den Anspruch
        // nur auf, statt selbst zu zaehlen.
        reservation.commit();
        if (xSemaphoreTake(done_sem, pdMS_TO_TICKS(timing::USB_SEMAPHORE_TIMEOUT_MS)) == pdTRUE) {
            ret = ctx->result;
            if (ret == ESP_OK && ctx->actual_bytes > sizeof(usb_setup_packet_t)) {
                // Parse the USB string descriptor
                uint8_t *desc_data = transfer->data_buffer + sizeof(usb_setup_packet_t);
                size_t desc_len = ctx->actual_bytes - sizeof(usb_setup_packet_t);
                
                if (desc_len >= 2) {
                    uint8_t bLength = desc_data[0];        // Total length of descriptor
                    uint8_t bDescriptorType = desc_data[1]; // Should be USB_B_DESCRIPTOR_TYPE_STRING (0x03)
                    
                    if (bDescriptorType == USB_B_DESCRIPTOR_TYPE_STRING && bLength >= 2) {
                        // USB string descriptors are UTF-16LE encoded, skip the 2-byte header
                        size_t string_data_len = std::min(static_cast<size_t>(bLength - 2), desc_len - 2);
                        uint8_t *string_data = desc_data + 2;
                        
                        // Convert UTF-16LE to ASCII (simplified, handles ASCII characters)
                        result.reserve(string_data_len / 2);
                        for (size_t i = 0; i < string_data_len; i += 2) {
                            if (i + 1 < string_data_len) {
                                uint16_t utf16_char = string_data[i] | (string_data[i + 1] << 8);
                                if (utf16_char < 128 && utf16_char > 0) { // ASCII range, non-null
                                    result += static_cast<char>(utf16_char);
                                } else if (utf16_char >= 128) {
                                    result += '?'; // Non-ASCII character placeholder
                                }
                            }
                        }
                        
                        // Trim trailing whitespace
                        while (!result.empty() && std::isspace(result.back())) {
                            result.pop_back();
                        }
                        
                        ESP_LOGI(ESP32_USB_TAG, "USB string descriptor %d: \"%s\"", string_index, result.c_str());
                    } else {
                        ESP_LOGW(ESP32_USB_TAG, "Invalid string descriptor: type=0x%02X, length=%d", bDescriptorType, bLength);
                        ret = ESP_ERR_INVALID_RESPONSE;
                    }
                } else {
                    ESP_LOGW(ESP32_USB_TAG, "String descriptor too short: %zu bytes", desc_len);
                    ret = ESP_ERR_INVALID_SIZE;
                }
            } else if (ret != ESP_OK) {
                ESP_LOGW(ESP32_USB_TAG, "USB string descriptor request failed: transfer status=%d (%s)",
                         static_cast<int>(ctx->status), esp_err_to_name(ret));
            } else {
                ESP_LOGW(ESP32_USB_TAG, "USB string descriptor request returned no data (transfer status=%d)",
                         static_cast<int>(ctx->status));
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGW(ESP32_USB_TAG, "USB string descriptor request timeout");
            ret = ESP_ERR_TIMEOUT;
            // Der Transfer bleibt eingereiht. Nicht auf data_buffer zugreifen und
            // nichts freigeben -- das erledigt der Callback ueber den Refcount.
        }
    } else {
        ESP_LOGW(ESP32_USB_TAG, "Failed to submit string descriptor request: %s", esp_err_to_name(ret));
        // Nicht eingereiht -> kein Callback. Die Reservierung bleibt uncommitted und
        // wird beim Verlassen der Funktion zurueckgenommen -- genau einmal.
        // Davon unabhaengig die Callback-Referenz des Kontexts aufloesen -- eigene
        // Buchfuehrung, bleibt wie sie ist.
        release_control_transfer_ctx(ctx);
    }
    
    // Nur die eigene Referenz zurueckgeben. Nach einem Timeout haelt der noch
    // ausstehende Callback die zweite und raeumt selbst auf, wenn er laeuft.
    release_control_transfer_ctx(ctx);
    return ret;
}

std::string Esp32UsbTransport::get_last_error() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_;
}

std::string Esp32UsbTransport::get_connection_reason() const {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    return connection_reason_;
}

// Private methods implementation

void Esp32UsbTransport::set_connection_reason(const std::string& reason) {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    connection_reason_ = reason;
}

void Esp32UsbTransport::set_last_error(const std::string& error) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = error;
    ESP_LOGW(ESP32_USB_TAG, "%s", error.c_str());
}

esp_err_t Esp32UsbTransport::setup_usb_host() {
    // Create USB library task - USB Host installation happens inside the task
    if (!usb_tasks_running_.load()) {
        usb_tasks_running_ = true;
        
        // Create USB Host Library task first
        BaseType_t task_created = xTaskCreate(usb_lib_task, "usb_lib_task", 4096, this, 2, &usb_lib_task_handle_);
        if (task_created != pdTRUE) {
            ESP_LOGE(ESP32_USB_TAG, "Failed to create USB Host Library task");
            usb_tasks_running_ = false;
            return ESP_FAIL;
        }
        
        // Give USB Host Library task time to initialize
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // Create USB client task
        task_created = xTaskCreate(usb_client_task, "usb_client_task", 6144, this, 3, &usb_client_task_handle_);
        if (task_created != pdTRUE) {
            ESP_LOGE(ESP32_USB_TAG, "Failed to create USB client task");
            usb_tasks_running_ = false;
            return ESP_FAIL;
        }
        
        ESP_LOGI(ESP32_USB_TAG, "USB Host tasks created successfully");
    }
    
    return ESP_OK;
}

esp_err_t Esp32UsbTransport::teardown_usb_host() {
    // Signal tasks to stop (they will self-terminate and handle USB cleanup)
    if (usb_tasks_running_.load()) {
        ESP_LOGI(ESP32_USB_TAG, "Stopping USB Host tasks...");
        usb_tasks_running_ = false;
        
        // Wait for tasks to self-terminate
        vTaskDelay(pdMS_TO_TICKS(500)); // Give tasks time to exit cleanly
        
        usb_client_task_handle_ = nullptr;
        usb_lib_task_handle_ = nullptr;
        
        ESP_LOGI(ESP32_USB_TAG, "USB Host tasks stopped");
    }
    
    // Release interface and device
    if (device_.dev_hdl) {
        ESP_LOGI(ESP32_USB_TAG, "Cleaning up device resources");
        release_and_close_device_locked();
    }
    
    if (device_.client_hdl) {
        ESP_LOGI(ESP32_USB_TAG, "Deregistering USB client");
        usb_host_client_deregister(device_.client_hdl);
        device_.client_hdl = nullptr;
    }
    
    // USB Host uninstallation happens inside usb_lib_task now
    return ESP_OK;
}

esp_err_t Esp32UsbTransport::register_usb_client() {
    // Register USB client in asynchronous mode for event-driven device detection
    usb_host_client_config_t client_config = {
        .is_synchronous = false,  // Use asynchronous mode for USB_HOST_CLIENT_EVENT_NEW_DEV events
        .max_num_event_msg = 5,
        .async = {
            .client_event_callback = usb_client_event_callback,
            .callback_arg = this
        }
    };
    
    esp_err_t ret = usb_host_client_register(&client_config, &device_.client_hdl);
    if (ret != ESP_OK) {
        set_last_error("Client register failed: " + std::string(esp_err_to_name(ret)));
        return ret;
    }
    
    ESP_LOGI(ESP32_USB_TAG, "USB client registered (handle=0x%p), waiting for device connection events...",
             device_.client_hdl);

    return ESP_OK;
}

esp_err_t Esp32UsbTransport::claim_interface() {
    const usb_config_desc_t *config_desc;
    esp_err_t ret = usb_host_get_active_config_descriptor(device_.dev_hdl, &config_desc);
    if (ret != ESP_OK) {
        set_last_error("Failed to get config descriptor");
        return ret;
    }
    
    // Find HID interface
    const usb_intf_desc_t *intf_desc = nullptr;
    int offset = 0;
    
    for (int i = 0; i < config_desc->bNumInterfaces; i++) {
        intf_desc = usb_parse_interface_descriptor(config_desc, i, 0, &offset);
        if (intf_desc && intf_desc->bInterfaceClass == USB_CLASS_HID) {
            device_.interface_num = intf_desc->bInterfaceNumber;
            break;
        }
    }
    
    if (!intf_desc || intf_desc->bInterfaceClass != USB_CLASS_HID) {
        set_last_error("No HID interface found");
        return ESP_ERR_NOT_FOUND;
    }
    
    ret = usb_host_interface_claim(device_.client_hdl, device_.dev_hdl, 
                                  device_.interface_num, 0);
    if (ret != ESP_OK) {
        set_last_error("Failed to claim interface: " + std::string(esp_err_to_name(ret)));
        return ret;
    }
    
    return ESP_OK;
}

esp_err_t Esp32UsbTransport::find_endpoints() {
    const usb_config_desc_t *config_desc;
    esp_err_t ret = usb_host_get_active_config_descriptor(device_.dev_hdl, &config_desc);
    if (ret != ESP_OK) {
        return ret;
    }
    
    int offset = 0;
    const usb_intf_desc_t *intf_desc = usb_parse_interface_descriptor(
        config_desc, device_.interface_num, 0, &offset);
    
    if (!intf_desc) {
        set_last_error("Interface descriptor not found");
        return ESP_ERR_NOT_FOUND;
    }
    
    // Parse endpoints correctly using ESP-IDF approach
    const usb_ep_desc_t *ep_desc = nullptr;
    
    ESP_LOGD(ESP32_USB_TAG, "Interface has %d endpoints", intf_desc->bNumEndpoints);
    
    for (int i = 0; i < intf_desc->bNumEndpoints; i++) {
        // Der Parser laeuft fuer jeden Index neu ab dem Interface-Deskriptor los und
        // erwartet dessen Offset als Startwert; er schreibt den Offset dabei fort
        // (usb_helpers.c:150-172). Ein ueber die Schleife durchgereichter Offset
        // laesst den zweiten Endpoint als fehlend erscheinen -- das Geraet gilt dann
        // faelschlich als INPUT-ONLY. Die IDF setzt ihn deshalb selbst je Index
        // zurueck (usb_host.c:1334-1335).
        int ep_offset = offset;
        ep_desc = usb_parse_endpoint_descriptor_by_index(intf_desc, i, config_desc->wTotalLength, &ep_offset);
        if (ep_desc) {
            if (USB_EP_DESC_GET_EP_DIR(ep_desc)) {
                // IN endpoint (device to host)
                device_.ep_in = ep_desc->bEndpointAddress;
                device_.max_packet_size_in = ep_desc->wMaxPacketSize;
                ESP_LOGD(ESP32_USB_TAG, "Found IN endpoint: 0x%02X (max packet size: %d)",
                         device_.ep_in, device_.max_packet_size_in);
            } else {
                // OUT endpoint (host to device)
                device_.ep_out = ep_desc->bEndpointAddress;
                device_.max_packet_size_out = ep_desc->wMaxPacketSize;
                ESP_LOGD(ESP32_USB_TAG, "Found OUT endpoint: 0x%02X (max packet size: %d)",
                         device_.ep_out, device_.max_packet_size_out);
            }
        } else {
            ESP_LOGW(ESP32_USB_TAG, "Failed to parse endpoint %d", i);
        }
    }

    if (device_.ep_in == 0) {
        set_last_error("No IN endpoint found");
        return ESP_ERR_NOT_FOUND;
    }

    // Detect input-only devices (no OUT endpoint)
    if (device_.ep_out == 0) {
        ESP_LOGW(ESP32_USB_TAG, "INPUT-ONLY HID device detected - no OUT endpoint available");
        ESP_LOGI(ESP32_USB_TAG, "Device supports HID GET_REPORT only (no SET_REPORT)");
    } else {
        ESP_LOGD(ESP32_USB_TAG, "Bidirectional device detected - has both IN and OUT endpoints");
    }
    
    return ESP_OK;
}

esp_err_t Esp32UsbTransport::submit_control_transfer(uint8_t bmRequestType, uint8_t bRequest,
                                                   uint16_t wValue, uint16_t wIndex,
                                                   uint8_t* data, size_t data_len,
                                                   uint32_t timeout_ms) {
    std::lock_guard<std::mutex> lock(device_mutex_);
    
    if (!device_.dev_hdl) {
        return ESP_ERR_INVALID_STATE;
    }
    
    usb_transfer_t *transfer;
    esp_err_t ret = usb_host_transfer_alloc(sizeof(usb_setup_packet_t) + data_len, 0, &transfer);
    if (ret != ESP_OK) {
        set_last_error("Transfer alloc failed: " + std::string(esp_err_to_name(ret)));
        return ret;
    }
    
    // Setup packet
    usb_setup_packet_t *setup = (usb_setup_packet_t *)transfer->data_buffer;
    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = data_len;
    
    if (data_len > 0 && data) {
        if (bmRequestType & USB_BM_REQUEST_TYPE_DIR_IN) {
            // IN transfer - device to host
            memset(transfer->data_buffer + sizeof(usb_setup_packet_t), 0, data_len);
        } else {
            // OUT transfer - host to device
            memcpy(transfer->data_buffer + sizeof(usb_setup_packet_t), data, data_len);
        }
    }
    
    transfer->device_handle = device_.dev_hdl;
    transfer->bEndpointAddress = 0; // Control endpoint
    transfer->callback = nullptr;
    transfer->context = nullptr;
    transfer->num_bytes = sizeof(usb_setup_packet_t) + data_len;
    transfer->timeout_ms = timeout_ms;
    
    ret = usb_host_transfer_submit_control(device_.client_hdl, transfer);
    if (ret != ESP_OK) {
        usb_host_transfer_free(transfer);
        set_last_error("Control transfer submit failed: " + std::string(esp_err_to_name(ret)));
        return ret;
    }
    
    // Copy response data back
    if (data_len > 0 && data && (bmRequestType & USB_BM_REQUEST_TYPE_DIR_IN)) {
        memcpy(data, transfer->data_buffer + sizeof(usb_setup_packet_t), data_len);
    }
    
    usb_host_transfer_free(transfer);
    return ESP_OK;
}

void Esp32UsbTransport::usb_client_event_callback(const usb_host_client_event_msg_t* event_msg, void* arg) {
    Esp32UsbTransport* transport = static_cast<Esp32UsbTransport*>(arg);
    
    switch (event_msg->event) {
        case USB_HOST_CLIENT_EVENT_NEW_DEV:
            ESP_LOGI(ESP32_USB_TAG, "New USB device detected: address=%d", event_msg->new_dev.address);
            transport->handle_new_device(event_msg->new_dev.address);
            break;
            
        case USB_HOST_CLIENT_EVENT_DEV_GONE:
            ESP_LOGI(ESP32_USB_TAG, "USB device disconnected");
            transport->handle_device_gone(event_msg->dev_gone.dev_hdl);
            break;
            
        default:
            ESP_LOGW(ESP32_USB_TAG, "Unhandled USB client event: %d", event_msg->event);
            break;
    }
}

esp_err_t Esp32UsbTransport::release_and_close_device_locked(bool release_interface) {
    if (!device_.dev_hdl) {
        return ESP_OK;  // nichts offen ist kein Fehler
    }

    // Die Reihenfolge ist Pflicht und nicht Geschmackssache: usb_host_device_close()
    // laeuft in ESP_ERR_INVALID_STATE, solange dieser Client noch ein Interface dieses
    // Geraets haelt (usb_host.c:1030-1041). Das Geraet bliebe dann beim Client
    // geoeffnet, waehrend wir sein Handle wegwerfen -- jedes spaetere
    // usb_host_device_open() auf dieselbe Adresse scheitert danach dauerhaft
    // (usb_host.c:1002-1006), und usb_host_client_deregister() ebenso.
    if (release_interface) {
        esp_err_t release_ret = usb_host_interface_release(device_.client_hdl, device_.dev_hdl,
                                                           device_.interface_num);
        if (release_ret != ESP_OK) {
            ESP_LOGW(ESP32_USB_TAG, "Interface-Freigabe gescheitert: %s", esp_err_to_name(release_ret));
        }
    }

    // Beide Rueckgaben werden geprueft und geloggt: dass sie frueher verworfen wurden,
    // hat den fehlenden Release in handle_new_device() so lange verdeckt.
    esp_err_t close_ret = usb_host_device_close(device_.client_hdl, device_.dev_hdl);

    // Das Handle wird nur weggeworfen, wenn es wirklich niemandem mehr gehoert.
    //
    // Frueher wurde es bedingungslos genullt. Scheitert der Close mit
    // ESP_ERR_INVALID_STATE -- weil noch ein Interface dieses Clients an dem Geraet
    // haengt (usb_host.c:1030-1041) --, bleibt das Geraet beim Client geoeffnet,
    // waehrend wir die einzige Moeglichkeit wegwerfen, es je wieder zu schliessen. Jedes
    // spaetere usb_host_device_open() auf dieselbe Adresse scheitert danach dauerhaft
    // (usb_host.c:1002-1006). Solange wir das Handle behalten, kann ein spaeterer Anlauf
    // -- etwa der naechste der Erholungsstufe 2 -- den Close nachholen.
    //
    // ESP_ERR_NOT_FOUND ist der Gegenfall und muss ausgenommen bleiben: der Client hat
    // dieses Geraet gar nicht geoeffnet, es gibt nichts festzuhalten. Behielten wir das
    // Handle auch dann, saehe handle_new_device() das Geraet fuer immer als "schon
    // verbunden" an und koennte es nie wieder oeffnen -- derselbe eingerastete Zustand,
    // nur von der anderen Seite.
    if (close_ret == ESP_OK || close_ret == ESP_ERR_NOT_FOUND) {
        if (close_ret != ESP_OK) {
            ESP_LOGW(ESP32_USB_TAG, "Geraet war beim Client gar nicht offen: %s",
                     esp_err_to_name(close_ret));
        }
        device_.dev_hdl = nullptr;
    } else {
        ESP_LOGE(ESP32_USB_TAG, "Geraet schliessen gescheitert: %s -- Handle wird behalten, "
                                "damit ein spaeterer Anlauf es noch schliessen kann",
                 esp_err_to_name(close_ret));
    }

    return close_ret;
}

esp_err_t Esp32UsbTransport::open_enumerated_devices() {
    int num_dev = 10;
    uint8_t dev_addr_list[10];

    esp_err_t ret = usb_host_device_addr_list_fill(num_dev, dev_addr_list, &num_dev);
    if (ret != ESP_OK) {
        ESP_LOGW(ESP32_USB_TAG, "Geraeteliste nicht lesbar: %s", esp_err_to_name(ret));
        set_connection_reason(std::string(usb_reason::LIST_FAILED) + ": " + esp_err_to_name(ret));
        return ret;
    }

    if (num_dev <= 0) {
        ESP_LOGI(ESP32_USB_TAG, "No existing USB devices found - waiting for connection events");
        set_connection_reason(usb_reason::NO_DEVICE);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(ESP32_USB_TAG, "Found %d existing USB devices:", num_dev);

    // Abbruch nach dem ersten Treffer. Ohne ihn laeuft handle_new_device() auch fuer
    // jedes weitere Geraet am Bus an, sieht dort device_.dev_hdl gesetzt und
    // ueberschreibt den Verbindungsgrund mit ALREADY_CONNECTED -- der Grundtext meldete
    // dann eine Ablehnung, obwohl das richtige Geraet gerade erfolgreich geoeffnet
    // wurde. Genau dieser Text ist im Ausfall die einzige Auskunft, die es gibt.
    for (int i = 0; i < num_dev && !connected_.load(); i++) {
        ESP_LOGI(ESP32_USB_TAG, "  Attempting to handle existing device at address %d", dev_addr_list[i]);
        handle_new_device(dev_addr_list[i]);
    }

    return ESP_OK;
}

void Esp32UsbTransport::handle_new_device(uint8_t dev_addr) {
    ESP_LOGI(ESP32_USB_TAG, "Handling new USB device at address %d", dev_addr);
    
    std::lock_guard<std::mutex> lock(device_mutex_);
    
    // Merkt sich, ob der Claim tatsaechlich stand. Nur dann darf -- und muss --
    // der Aufraeumpfad am Ende das Interface wieder freigeben.
    bool interface_claimed = false;
    
    // Check if we already have a device connected
    if (device_.dev_hdl != nullptr) {
        ESP_LOGW(ESP32_USB_TAG, "Device already connected - skipping new device at address %d", dev_addr);
        set_connection_reason(usb_reason::ALREADY_CONNECTED);
        return;
    }
    
    // Open the device
    esp_err_t ret = usb_host_device_open(device_.client_hdl, dev_addr, &device_.dev_hdl);
    if (ret != ESP_OK) {
        ESP_LOGE(ESP32_USB_TAG, "Failed to open device at address %d: %s", dev_addr, esp_err_to_name(ret));
        set_connection_reason(std::string(usb_reason::OPEN_FAILED) + ": " + esp_err_to_name(ret));
        return;
    }
    
    ESP_LOGI(ESP32_USB_TAG, "Successfully opened USB device at address %d", dev_addr);
    
    // Get device information
    usb_device_info_t dev_info;
    ret = usb_host_device_info(device_.dev_hdl, &dev_info);
    if (ret != ESP_OK) {
        ESP_LOGE(ESP32_USB_TAG, "Failed to get device info: %s", esp_err_to_name(ret));
        set_connection_reason(std::string(usb_reason::INFO_FAILED) + ": " + esp_err_to_name(ret));
        usb_host_device_close(device_.client_hdl, device_.dev_hdl);
        device_.dev_hdl = nullptr;
        return;
    }
    
    device_.address = dev_addr;
    device_.speed = dev_info.speed;
    
    // Get device descriptor to extract VID/PID
    const usb_device_desc_t* device_desc;
    ret = usb_host_get_device_descriptor(device_.dev_hdl, &device_desc);
    if (ret == ESP_OK) {
        device_.vendor_id = device_desc->idVendor;
        device_.product_id = device_desc->idProduct;
        
        ESP_LOGI(ESP32_USB_TAG, "USB device opened: VID=0x%04X, PID=0x%04X, Speed=%d", 
                 device_.vendor_id, device_.product_id, dev_info.speed);
        
        // Check if this is a UPS device (HID class)
        if (device_desc->bDeviceClass == USB_CLASS_HID || 
            device_desc->bDeviceClass == 0x00) { // Device class defined at interface level
            
            // Try to claim HID interface and find endpoints
            ret = claim_interface();
            if (ret == ESP_OK) {
                interface_claimed = true;
                ret = find_endpoints();
                if (ret == ESP_OK) {
                    connected_ = true;
                    char reason[96];
                    snprintf(reason, sizeof(reason), "%s (VID 0x%04X, PID 0x%04X)",
                             usb_reason::CONNECTED, device_.vendor_id, device_.product_id);
                    set_connection_reason(reason);
                    ESP_LOGI(ESP32_USB_TAG, "UPS device successfully configured and ready");
                    return;
                }
                // find_endpoints() hinterlaesst den Grund in last_error_.
                ESP_LOGE(ESP32_USB_TAG, "Endpoint discovery failed: %s", get_last_error().c_str());
                set_connection_reason(std::string(usb_reason::ENDPOINTS_FAILED) + ": " + get_last_error());
            } else {
                // claim_interface() hinterlaesst den Grund in last_error_.
                ESP_LOGE(ESP32_USB_TAG, "HID interface claim failed: %s", get_last_error().c_str());
                set_connection_reason(std::string(usb_reason::CLAIM_FAILED) + ": " + get_last_error());
            }
        } else {
            ESP_LOGW(ESP32_USB_TAG, "Connected device is not a HID device (class=0x%02X)", device_desc->bDeviceClass);
            char reason[64];
            snprintf(reason, sizeof(reason), "%s (class 0x%02X)",
                     usb_reason::NOT_HID, device_desc->bDeviceClass);
            set_connection_reason(reason);
        }
    } else {
        // Frueher der einzige voellig stumme Zweig: ohne Deskriptor fiel die
        // Funktion direkt ins Aufraeumen und hinterliess keinerlei Spur.
        ESP_LOGE(ESP32_USB_TAG, "Failed to get device descriptor: %s", esp_err_to_name(ret));
        set_connection_reason(std::string(usb_reason::DESCRIPTOR_FAILED) + ": " + esp_err_to_name(ret));
    }
    
    // Aufraeumen nach einem Fehlschlag. Freigeben nur, wenn der Claim wirklich stand;
    // die Begruendung der Reihenfolge steht in release_and_close_device_locked().
    release_and_close_device_locked(interface_claimed);
}

void Esp32UsbTransport::handle_device_gone(usb_device_handle_t dev_hdl) {
    ESP_LOGI(ESP32_USB_TAG, "Handling USB device disconnection");
    
    std::lock_guard<std::mutex> lock(device_mutex_);
    
    if (device_.dev_hdl == dev_hdl) {
        const bool was_connected = connected_.load();
        connected_ = false;

        char reason[96];
        snprintf(reason, sizeof(reason), "%s (VID 0x%04X, PID 0x%04X, %s)",
                 usb_reason::DISCONNECTED, device_.vendor_id, device_.product_id,
                 was_connected ? "was in use" : "was not yet ready");
        set_connection_reason(reason);
        
        // Clean up device resources
        release_and_close_device_locked();
        
        // Reset device info
        device_.address = 0;
        device_.vendor_id = 0;
        device_.product_id = 0;
        
        ESP_LOGI(ESP32_USB_TAG, "USB device disconnected and cleaned up");
    }
}

bool Esp32UsbTransport::request_device_reopen() {
    // Ohne laufende Tasks wuerde der Auftrag nie abgearbeitet und die Stufe haenge fuer
    // immer auf PENDING -- ehrlich ablehnen ist besser als still liegenbleiben.
    if (!initialized_.load() || !usb_tasks_running_.load()) {
        return false;
    }

    if (reopen_result_.load(std::memory_order_acquire) == ReopenResult::PENDING) {
        return false;  // laeuft schon
    }

    // Erst die Frist, dann die Flagge: der usb_client_task liest beides und darf die
    // Flagge nicht sehen, bevor der Stempel steht -- sonst rechnete er die Frist gegen
    // den Stempel des vorigen Auftrags und gaebe sofort auf.
    reopen_requested_tick_.store(xTaskGetTickCount(), std::memory_order_relaxed);
    reopen_result_.store(ReopenResult::PENDING, std::memory_order_release);

    ESP_LOGW(ESP32_USB_TAG, "Erholungsstufe 2 beauftragt: Geraet schliessen und neu oeffnen");
    return true;
}

void Esp32UsbTransport::abandon_device_reopen() {
    if (reopen_result_.load(std::memory_order_acquire) != ReopenResult::PENDING) {
        return;
    }

    // Arbeitet der usb_client_task gerade wirklich daran, bleibt der Auftrag stehen: er
    // haengt dann in einem USB-Aufruf und meldet gleich selbst ein Ergebnis. Es von
    // aussen zu ueberschreiben hiesse, dem Task ins Wort zu fallen -- und ein spaeter
    // eintreffendes echtes Ergebnis wuerde einen inzwischen neu gestellten Auftrag
    // ueberschreiben.
    if (reopen_busy_.load(std::memory_order_acquire)) {
        ESP_LOGW(ESP32_USB_TAG, "Erholungsstufe 2 laeuft noch am Geraet -- Auftrag bleibt stehen");
        return;
    }

    // Sonst hat den Auftrag niemand angenommen. Ohne diesen Ausgang bliebe die Flagge
    // fuer immer stehen, jeder weitere Auftrag wuerde abgelehnt, und die naechste Stufe
    // bekaeme nie das Signal, dass diese hier fertig ist.
    ESP_LOGE(ESP32_USB_TAG, "Erholungsstufe 2 aufgegeben: der usb_client_task hat den Auftrag "
                            "nicht angenommen");
    reopen_result_.store(ReopenResult::FAILED, std::memory_order_release);
}

void Esp32UsbTransport::service_reopen_request() {
    if (reopen_result_.load(std::memory_order_acquire) != ReopenResult::PENDING) {
        return;
    }

    // Ab hier arbeitet dieser Task an dem Auftrag. Die Flagge haelt
    // abandon_device_reopen() davon ab, ihm ins Wort zu fallen, und faellt beim
    // Verlassen der Funktion von selbst wieder -- auf jedem der fuenf Ruecksprungwege.
    ScopedFlag busy(reopen_busy_);

    bool device_was_open = false;
    bool device_still_open = false;
    {
        std::lock_guard<std::mutex> lock(device_mutex_);

        // Die Vorbedingung wird hier geprueft und nicht beim Ausloesen. Zwischen dieser
        // Zeile und dem eigentlichen usb_host_device_close() liegt allerdings noch das
        // usb_host_interface_release(), das seinerseits vTaskDelay(10) einlegen kann
        // (usb_host.c:1483-1494) -- "unmittelbar davor" ist die Pruefung also nicht, und
        // darauf beruht die Sicherheit auch nicht. Sie beruht auf dem Sperrabschnitt:
        //
        // Ein Aufrufer von hid_get_report() erhoeht den Zaehler, *bevor* er
        // device_.dev_hdl unter derselben Sperre kopiert (ControlTransferReservation).
        // Wer die Sperre haelt und 0 liest, weiss damit, dass niemand eine Kopie des
        // Handles haelt. Der Zaehler kann waehrend des Sperrabschnitts durchaus auf 1
        // steigen -- die Reservierung liegt vor der Sperre --, aber jener Aufrufer
        // blockiert dann an der Sperre und findet danach nullptr vor. Ein *Submit* kann
        // in diesem Fenster also nicht stattfinden, und nur ein Submit erhoeht das
        // num_ctrl_xfers_inflight des Stacks. Die Null gilt fuer den ganzen
        // Sperrabschnitt, nicht bloss fuer diese Zeile.
        //
        // Ohne diese Zusage ist ein Close mit eingereihtem EP0-Transfer kein Risiko,
        // sondern eine Gewissheit: usbh_dev_close() prueft beim Uebergang auf
        // open_count == 0 assert(num_ctrl_xfers_inflight == 0) (usbh.c:1058), und die
        // Asserts sind auf diesem Build scharf.
        const int inflight = inflight_control_.load(std::memory_order_acquire);
        if (inflight != 0) {
            const TickType_t waited = xTaskGetTickCount() - reopen_requested_tick_.load(std::memory_order_relaxed);
            if (waited < pdMS_TO_TICKS(recovery::STAGE2_INFLIGHT_WAIT_MS)) {
                // Naechster Durchlauf der Ereignisschleife, in ~110 ms. Der Callback
                // eines regulaeren Transfers laeuft in genau dieser Schleife.
                return;
            }

            // Frist abgelaufen. Aufgeben statt warten: heruntergezaehlt wird nur vom
            // Completion-Callback, und bei verkeiltem Bus kommt der nie. Eine Stufe, die
            // ewig auf ihre Vorbedingung wartet, blockiert die Erholung fuer immer --
            // deshalb hier ein Misserfolg, an dem Stufe 3 erkennt, dass sie dran ist.
            ESP_LOGW(ESP32_USB_TAG,
                     "Erholungsstufe 2 aufgegeben: %d Control-Transfer(s) auch nach %u ms noch "
                     "in der Schwebe -- Schliessen waere ein sicherer Absturz",
                     inflight, static_cast<unsigned>(recovery::STAGE2_INFLIGHT_WAIT_MS));
            reopen_result_.store(ReopenResult::BLOCKED_INFLIGHT, std::memory_order_release);
            return;
        }

        // Unbedingt, nicht nur wenn gerade ein Handle offen war: der Erfolg der Stufe
        // wird unten an connected_ abgelesen, und dieser Wert soll dann von *dieser*
        // Stufe stammen und nicht von einer fremden Invariante. Ohne offenes Handle
        // steht er ohnehin schon auf false; steht er es nicht, war er falsch.
        connected_.store(false);

        device_was_open = device_.dev_hdl != nullptr;
        if (device_was_open) {
            release_and_close_device_locked();
            // Der Helfer behaelt das Handle, wenn der Close gescheitert ist -- dann ist
            // das Geraet beim Client noch offen und ein usb_host_device_open() darauf
            // koennte nur ESP_ERR_INVALID_STATE liefern.
            device_still_open = device_.dev_hdl != nullptr;
            if (!device_still_open) {
                device_.address = 0;
            }
        }
    }

    if (device_still_open) {
        // Kein Neu-Oeffnen auf ein Geraet, das noch offen ist. Der naechste Anlauf der
        // Stufe holt den Close nach; das Handle ist dafuer absichtlich stehengeblieben.
        ESP_LOGE(ESP32_USB_TAG, "Erholungsstufe 2 ohne Erfolg: Geraet liess sich nicht "
                                "schliessen, Neu-Oeffnen entfaellt");
        reopen_result_.store(ReopenResult::FAILED, std::memory_order_release);
        return;
    }

    if (device_was_open) {
        ESP_LOGI(ESP32_USB_TAG, "Erholungsstufe 2: Geraet geschlossen, oeffne neu");
    } else {
        // Das ist das Bild des beobachteten Ausfalls: der Stack fuehrt das Geraet noch
        // (device_count() == 1), unser Client hat aber laengst kein Handle mehr. Dann
        // gibt es nichts zu schliessen und die Stufe besteht nur aus dem Neu-Oeffnen.
        ESP_LOGI(ESP32_USB_TAG, "Erholungsstufe 2: kein offenes Geraet, oeffne neu");
    }
    set_connection_reason(usb_reason::REOPENING);

    // handle_new_device() nimmt device_mutex_ selbst -- deshalb steht der Aufruf
    // ausserhalb des Sperrabschnitts oben. Die Sperre ist nicht rekursiv.
    esp_err_t ret = open_enumerated_devices();
    const bool ok = (ret == ESP_OK) && connected_.load();

    if (ok) {
        ESP_LOGI(ESP32_USB_TAG, "Erholungsstufe 2 abgeschlossen: Geraet wieder offen");
    } else {
        // Kein erneuter Anlauf von hier aus: fuehrt der Stack das Geraet gar nicht mehr,
        // gibt es nichts zu oeffnen, und Wiederholen wuerde nur die naechste Stufe
        // verdecken. Die Sperrfrist der Stufe entscheidet ueber den naechsten Anlauf.
        // Nicht esp_err_to_name(ret) allein: ret ist auch dann ESP_OK, wenn ein Geraet
        // gefunden, aber nicht beansprucht werden konnte. Den Zweig nennt der Grundtext.
        ESP_LOGW(ESP32_USB_TAG, "Erholungsstufe 2 ohne Erfolg: %s (Geraeteliste: %s, Stack fuehrt %d)",
                 get_connection_reason().c_str(), esp_err_to_name(ret), device_count());
    }
    reopen_result_.store(ok ? ReopenResult::SUCCESS : ReopenResult::FAILED, std::memory_order_release);
}

// ==================== Erholungsstufe 3: Root-Port-Power-Zyklus ====================
//
// Die Massnahme, um die es in diesem ganzen Zyklus geht. usb_host_endpoint_halt(),
// _flush() und _clear() lehnen Endpunktadresse 0 ausdruecklich ab (usbh.c:197-207) --
// einen eingereihten EP0-Transfer abzubrechen ist ueber die oeffentliche API nicht
// moeglich. Der einzige Weg zurueck ist ein Ereignis, das den Stack selbst dazu bringt,
// EP0 zu spuelen, und das einzige, das man ohne Umstecken ausloesen kann, ist das
// Abschalten des Root-Ports.
//
// Er raeumt sauber ab: der Disconnect ist ein eigener Core-Interrupt, den
// usb_dwc_hal_port_deinit() nicht maskiert; USBH setzt daraufhin
// EPn_HALT_FLUSH | EP0_FLUSH | EP0_DEQUEUE | PROP_GONE_EVT in genau dieser Reihenfolge
// (usbh.c:894-919, :745-760), die Callbacks laufen mit USB_TRANSFER_STATUS_NO_DEVICE an
// (hcd_dwc.c:1807, :1820), und num_ctrl_xfers_inflight steht auf 0, *bevor* DEV_GONE
// beim Client ankommt. Weder hcd_urb_dequeue():2661 noch usbh.c:1058 koennen feuern.
//
// Er hat aber zwei eigene Panik-Pfade, und die werden ausschliesslich durch die
// Reihenfolge vermieden -- die Asserts sind auf diesem Build scharf
// (CONFIG_COMPILER_OPTIMIZATION_ASSERTION_LEVEL=2):
//   hub.c:435 -- Abschalten ohne enumeriertes Geraet. hub_root_stop() setzt
//     root_port_state bedingungslos auf NOT_POWERED (hub.c:660), der Disconnect-Handler
//     leitet daraus "da war ein Geraet" ab (hub.c:424), und dev_tree_node_dev_gone()
//     liefert dann ESP_ERR_NOT_FOUND in ein ESP_ERROR_CHECK. Dagegen: Schritt 2.
//   hub.c:666 -- hcd_port_command() fuehrt nichts aus, solange ein Port-Ereignis
//     unbearbeitet ansteht (hcd_dwc.c:1457); hub_root_stop() haelt das fuer unmoeglich.
//     Dagegen: nur aus dem usb_lib_task und nur unmittelbar nach der Rueckkehr aus
//     usb_host_lib_handle_events().
//
// Vollstaendige Herleitung mit allen Belegstellen: docs/hid-robustheit.md, Abschnitt 5,
// "Stufe 3", einzeln geprueft in docs/hid-robustheit/pruefung-v3-portpower.md.

// Schritt 1, Loop-Task-Haelfte: Flagge setzen und den Lib-Task wecken. Mehr passiert
// hier nicht -- alles Weitere laeuft im usb_lib_task.
bool Esp32UsbTransport::request_port_power_cycle() {
    // Ohne laufende Tasks wuerde der Auftrag nie abgearbeitet und die Stufe haenge fuer
    // immer auf PENDING -- ehrlich ablehnen ist besser als still liegenbleiben.
    if (!initialized_.load() || !usb_tasks_running_.load()) {
        return false;
    }

    if (port_power_result_.load(std::memory_order_acquire) == PortPowerResult::PENDING) {
        return false;  // laeuft schon
    }

    port_power_result_.store(PortPowerResult::PENDING, std::memory_order_release);
    port_power_requested_.store(true, std::memory_order_release);

    // Der Lib-Task haengt in usb_host_lib_handle_events(portMAX_DELAY, ...). Im Ausfall
    // laeuft kein Verkehr mehr, es kommt also womoeglich nie wieder ein Ereignis, das
    // ihn von selbst weckt -- ohne diesen Anstoss bliebe der Auftrag ewig liegen.
    esp_err_t ret = usb_host_lib_unblock();
    if (ret != ESP_OK) {
        ESP_LOGE(ESP32_USB_TAG, "Erholungsstufe 3: usb_host_lib_unblock() fehlgeschlagen: %s",
                 esp_err_to_name(ret));
        port_power_requested_.store(false, std::memory_order_release);
        port_power_result_.store(PortPowerResult::FAILED, std::memory_order_release);
        return false;
    }

    ESP_LOGW(ESP32_USB_TAG, "Erholungsstufe 3 beauftragt: Root-Port stromlos schalten");
    return true;
}

void Esp32UsbTransport::abandon_port_power_cycle() {
    if (port_power_result_.load(std::memory_order_acquire) != PortPowerResult::PENDING) {
        return;
    }

    // Laeuft die Zustandsmaschine wirklich, bleibt der Auftrag stehen: jede ihrer
    // Wartephasen hat eine eigene Frist, sie beantwortet ihn also von selbst. Ihn von
    // aussen fuer verloren zu erklaeren hiesse, mitten im Zyklus einen Port
    // zurueckzulassen, den niemand mehr einschaltet.
    if (port_power_stage_.load(std::memory_order_acquire) != PortPowerStage::IDLE) {
        ESP_LOGW(ESP32_USB_TAG, "Erholungsstufe 3 laeuft noch am Port -- Auftrag bleibt stehen");
        return;
    }

    // Sonst hat den Auftrag niemand angenommen: der usb_lib_task ist nicht bis zur
    // Ereignisschleife gekommen. Ohne diesen Ausgang bliebe die Flagge fuer immer
    // stehen und jeder weitere Auftrag wuerde abgelehnt.
    ESP_LOGE(ESP32_USB_TAG, "Erholungsstufe 3 aufgegeben: der usb_lib_task hat den Auftrag "
                            "nicht angenommen");
    port_power_requested_.store(false, std::memory_order_release);
    // Auf ein Ereignis aus einem aufgegebenen Auftrag darf der naechste nicht bauen.
    all_free_seen_.store(false, std::memory_order_release);
    port_power_result_.store(PortPowerResult::FAILED, std::memory_order_release);
}

void Esp32UsbTransport::finish_port_power_cycle(PortPowerResult result, const char *grund) {
    port_power_stage_.store(PortPowerStage::IDLE, std::memory_order_release);
    port_power_on_attempts_ = 0;
    // Der Merker gehoert zu genau diesem Durchlauf. Bliebe er stehen, saehe der naechste
    // Zyklus in Schritt 6 ein altes Ereignis und liefe sofort weiter -- dieselbe
    // Einrast-Fehlerklasse, an der dieser Zyklus schon mehrfach repariert hat.
    all_free_seen_.store(false, std::memory_order_release);
    port_power_result_.store(result, std::memory_order_release);

    if (result == PortPowerResult::SUCCESS) {
        ESP_LOGI(ESP32_USB_TAG, "Erholungsstufe 3 abgeschlossen: %s", grund);
    } else {
        ESP_LOGE(ESP32_USB_TAG, "Erholungsstufe 3 beendet: %s", grund);
    }
}

// Schritt 2 und 3. Nur aus service_port_power_cycle() und damit nur aus dem usb_lib_task.
void Esp32UsbTransport::begin_port_power_cycle() {
    // --- Schritt 2: Vorbedingung. Ohne genau ein enumeriertes Geraet am Root-Port
    // laeuft das Abschalten in ESP_ERROR_CHECK(dev_tree_node_dev_gone(...)) (hub.c:435).
    usb_host_lib_info_t info{};
    esp_err_t ret = usb_host_lib_info(&info);
    if (ret != ESP_OK) {
        finish_port_power_cycle(PortPowerResult::SKIPPED,
                                "usb_host_lib_info() nicht lesbar, Vorbedingung unbeweisbar");
        return;
    }
    if (info.num_devices != 1) {
        char grund[112];
        snprintf(grund, sizeof(grund),
                 "der Stack fuehrt %d Geraet(e) statt genau eines -- Abschalten waere eine Panik "
                 "(hub.c:435)", info.num_devices);
        finish_port_power_cycle(PortPowerResult::SKIPPED, grund);
        return;
    }

    // --- Schritt 3: abschalten. Vorher wird nichts geschlossen und nichts freigegeben:
    // ein usb_host_device_close() mit eingereihtem EP0-Transfer laeuft sicher in
    // assert(num_ctrl_xfers_inflight == 0) (usbh.c:1058), und
    // usb_host_device_free_all() loest den eingereihten Transfer gar nicht erst auf
    // (usbh.c:977-983). Die Reihenfolge ist umgekehrt: erst abschalten, das raeumt ab,
    // der Close kommt danach von selbst ueber USB_HOST_CLIENT_EVENT_DEV_GONE.

    // Vor dem Start und nicht erst beim Warten: das Flag setzt der Lib-Task selbst, und
    // ein stehengebliebenes aus einer frueheren Trennung liesse Schritt 6 sofort
    // weiterlaufen, ohne dass je etwas abgeraeumt worden waere.
    all_free_seen_.store(false, std::memory_order_release);

    set_connection_reason(usb_reason::POWER_CYCLING);

    ret = usb_host_lib_set_root_port_power(false);
    if (ret != ESP_OK) {
        // Kein zweiter Versuch: hub_root_stop() ist idempotent und liefert einen Fehler
        // nur, wenn der Hub-Treiber gar nicht installiert ist. Wiederholen aendert daran
        // nichts, und der gefaehrliche Fall waere ohnehin schon in den assert gelaufen.
        char grund[112];
        snprintf(grund, sizeof(grund), "Abschalten des Root-Ports fehlgeschlagen: %s",
                 esp_err_to_name(ret));
        finish_port_power_cycle(PortPowerResult::FAILED, grund);
        return;
    }

    ESP_LOGW(ESP32_USB_TAG, "Erholungsstufe 3: Root-Port ist stromlos, warte auf das Abraeumen");
    port_power_phase_start_ = xTaskGetTickCount();
    port_power_on_attempts_ = 0;
    port_power_stage_.store(PortPowerStage::WAIT_GONE, std::memory_order_release);

    // --- Schritt 4 laeuft jetzt von selbst im Stack: DISCONNINT -> hub.c:424 ->
    // usbh_devs_remove() -> EPn halt/flush, EP0 flush + dequeue mit NO_DEVICE, danach
    // DEV_GONE an den Client.
    // --- Schritt 5 laeuft im usb_client_task: das bestehende handle_device_gone() gibt
    // das Interface frei und schliesst das Geraet. Ohne diesen Close kein Free, kein
    // Recycle und kein Wiedereinschalten (hcd_port_recover(), hcd_dwc.c:1553-1555).
}

void Esp32UsbTransport::service_port_power_cycle() {
    const TickType_t now = xTaskGetTickCount();

    switch (port_power_stage_.load(std::memory_order_acquire)) {
        case PortPowerStage::IDLE: {
            // Schritt 1, Lib-Task-Haelfte: die Flagge genau einmal konsumieren. Nur bei
            // IDLE -- ein zweiter Zyklus in einen laufenden hinein waere der zweite
            // Power-OFF, vor dem die Gegenpruefung ausdruecklich warnt.
            if (!port_power_requested_.exchange(false, std::memory_order_acq_rel)) {
                return;
            }
            // Erst die Zustandsmaschine als belegt melden, dann pruefen und schalten.
            // Andernfalls saehe abandon_port_power_cycle() in genau diesem Fenster ein
            // IDLE, erklaerte den Auftrag fuer nicht angenommen -- und der Zyklus liefe
            // trotzdem los, mit einem Ergebnisfeld, das schon jemand anders beschrieben
            // hat.
            port_power_stage_.store(PortPowerStage::STARTING, std::memory_order_release);
            begin_port_power_cycle();
            return;
        }

        case PortPowerStage::STARTING:
            // Uebergangszustand innerhalb eines einzigen Durchlaufs von
            // begin_port_power_cycle(); hierher kommt die Schleife nie zurueck.
            return;

        case PortPowerStage::WAIT_GONE: {
            // --- Schritt 6: auf USB_HOST_LIB_EVENT_FLAGS_ALL_FREE warten. Das Flag
            // steht nur fuer einen Durchlauf der Ereignisschleife an; gemerkt hat es
            // die Schleife unten in all_free_seen_.
            if (all_free_seen_.load(std::memory_order_acquire)) {
                all_free_seen_.store(false, std::memory_order_release);
                ESP_LOGI(ESP32_USB_TAG, "Erholungsstufe 3: alle Geraete freigegeben, schalte ein");
                port_power_phase_start_ = now;
                port_power_on_attempts_ = 0;
                port_power_last_on_attempt_ = 0;
                port_power_stage_.store(PortPowerStage::WAIT_POWER_ON, std::memory_order_release);
                return;
            }

            // --- Schritt 7: bleibt es aus, wird *nicht* erneut abgeschaltet und *nicht*
            // deinstalliert. Dann hat der Client das Geraet nicht geschlossen, es kommt
            // nie zur Port-Recovery, und der Port bliebe stromlos -- ohne Panik und ohne
            // Log. Der einzige Ausweg ist der Neustart, und den faehrt der Loop-Task.
            if ((now - port_power_phase_start_) >= pdMS_TO_TICKS(recovery::PORT_POWER_ALL_FREE_MS)) {
                finish_port_power_cycle(PortPowerResult::REBOOT_REQUIRED,
                                        "kein ALL_FREE nach dem Abschalten -- der Port bleibt "
                                        "stromlos, nur ein Neustart hilft noch");
            }
            return;
        }

        case PortPowerStage::WAIT_POWER_ON: {
            // --- Schritt 8: einschalten, mit Wiederholung. _port_cmd_power_on() verlangt
            // HCD_PORT_STATE_NOT_POWERED (hcd_dwc.c:1210-1223); steht der HCD-Port noch
            // in RECOVERY, kommt ESP_ERR_INVALID_STATE zurueck, ohne dass etwas
            // geschehen waere. Ohne Wiederholung bliebe der Port dauerhaft stromlos --
            // die stille Falle des Einschaltens.
            //
            // Abstand halten. Die Frist unten rechnet in Wanduhrzeit; ohne diesen
            // Abstand wuerde sie in Runden, die sofort zurueckkehren, mit hunderten
            // wirkungslosen Port-Kommandos gefuellt statt mit rund zehn.
            if (port_power_on_attempts_ > 0 &&
                (now - port_power_last_on_attempt_) < pdMS_TO_TICKS(recovery::PORT_POWER_POLL_MS)) {
                return;
            }

            port_power_on_attempts_++;
            port_power_last_on_attempt_ = now;
            esp_err_t ret = usb_host_lib_set_root_port_power(true);
            if (ret == ESP_OK) {
                ESP_LOGI(ESP32_USB_TAG, "Erholungsstufe 3: Root-Port wieder bestromt (Versuch %u), "
                                        "warte auf die Neu-Enumeration",
                         static_cast<unsigned>(port_power_on_attempts_));
                port_power_phase_start_ = now;
                port_power_stage_.store(PortPowerStage::WAIT_NEW_DEV, std::memory_order_release);
                return;
            }

            if (ret == ESP_ERR_INVALID_STATE &&
                (now - port_power_phase_start_) < pdMS_TO_TICKS(recovery::PORT_POWER_ON_RETRY_MS)) {
                // Die Port-Recovery ist noch nicht durch. Naechste Runde der
                // Ereignisschleife.
                //
                // Die Frist ist bewusst in Wanduhrzeit gerechnet und nicht in Runden:
                // eine Runde dauert nur dann rund PORT_POWER_POLL_MS, wenn wirklich
                // nichts passiert. Liegt ein Ereignis an oder kehrt handle_events() mit
                // einem Fehler zurueck, kommt sie sofort wieder -- ein Rundenzaehler
                // waere dann in Mikrosekunden verbraucht und das Einschalten haette
                // faktisch nur einen einzigen Anlauf gehabt. port_power_on_attempts_
                // zaehlt deshalb nur noch fuers Log mit.
                ESP_LOGD(ESP32_USB_TAG, "Erholungsstufe 3: Einschalten noch nicht moeglich "
                                        "(Versuch %u, noch %u ms Frist)",
                         static_cast<unsigned>(port_power_on_attempts_),
                         static_cast<unsigned>(recovery::PORT_POWER_ON_RETRY_MS -
                                               pdTICKS_TO_MS(now - port_power_phase_start_)));
                return;
            }

            char grund[144];
            snprintf(grund, sizeof(grund),
                     "Einschalten des Root-Ports auch nach %u ms und %u Versuchen fehlgeschlagen: %s",
                     static_cast<unsigned>(pdTICKS_TO_MS(now - port_power_phase_start_)),
                     static_cast<unsigned>(port_power_on_attempts_), esp_err_to_name(ret));
            finish_port_power_cycle(PortPowerResult::REBOOT_REQUIRED, grund);
            return;
        }

        case PortPowerStage::WAIT_NEW_DEV: {
            // --- Schritt 9 laeuft im usb_client_task: USB_HOST_CLIENT_EVENT_NEW_DEV ->
            // das bestehende handle_new_device() oeffnet und beansprucht neu.
            //
            // --- Schritt 10: erst nach dem geglueckten Claim ist der Zyklus zu Ende.
            // connected_ wird an genau einer Stelle true, naemlich dort (:1104) -- ein
            // frueheres Ende meldete Erfolg, ohne dass jemand mit dem Geraet reden kann.
            if (connected_.load()) {
                finish_port_power_cycle(PortPowerResult::SUCCESS,
                                        "Geraet neu enumeriert und beansprucht");
                return;
            }

            if ((now - port_power_phase_start_) >= pdMS_TO_TICKS(recovery::PORT_POWER_NEW_DEV_MS)) {
                finish_port_power_cycle(PortPowerResult::REBOOT_REQUIRED,
                                        "kein neues Geraet nach dem Einschalten -- die USV meldet "
                                        "sich nicht zurueck");
            }
            return;
        }
    }
}

void Esp32UsbTransport::usb_lib_task(void* arg) {
    Esp32UsbTransport* transport = static_cast<Esp32UsbTransport*>(arg);
    
    ESP_LOGI(ESP32_USB_TAG, "USB Host Library task starting...");
    
    // Initialize USB Host library inside task (following working prototype)
    usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1
    };

    esp_err_t ret = usb_host_install(&host_config);
    if (ret != ESP_OK) {
        ESP_LOGE(ESP32_USB_TAG, "USB Host install failed: %s", esp_err_to_name(ret));
        transport->usb_tasks_running_ = false; // Stop other tasks
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(ESP32_USB_TAG, "USB Host library installed successfully");
    
    // Main USB Host event loop - following working prototype pattern
    bool has_clients = true;
    bool has_devices = false;
    
    while (has_clients && transport->usb_tasks_running_.load()) {
        uint32_t event_flags = 0;

        // Ausserhalb eines Erholungszyklus wird blockierend gewartet -- der Task soll
        // schlafen, solange nichts passiert. Waehrend eines Zyklus darf er das nicht:
        // seine Fristen laufen weiter, und im Ausfall kommt womoeglich gar kein Ereignis
        // mehr, das ihn wecken wuerde. Ein WAIT_GONE, das nie nachrechnet, waere genau
        // der stille Stillstand, gegen den Schritt 7 gebaut ist.
        const bool cycle_running =
            transport->port_power_stage_.load(std::memory_order_acquire) != PortPowerStage::IDLE;
        const TickType_t wait_ticks =
            cycle_running ? pdMS_TO_TICKS(recovery::PORT_POWER_POLL_MS) : portMAX_DELAY;

        ret = usb_host_lib_handle_events(wait_ticks, &event_flags);

        if (ret == ESP_ERR_TIMEOUT) {
            // In diesem Fenster ist nichts passiert. Das ist waehrend eines Zyklus der
            // Regelfall und kein Fehler -- weiter unten wird trotzdem nachgerechnet.
            event_flags = 0;
        } else if (ret != ESP_OK) {
            ESP_LOGE(ESP32_USB_TAG, "USB Host event handling failed: %s", esp_err_to_name(ret));
            // Kein "continue": die Zustandsmaschine des Port-Zyklus muss auch dann ihre
            // Fristen nachrechnen, wenn die Ereignisschleife klemmt. Sonst haengt der
            // Port stromlos an einem Fehler, der mit ihm nichts zu tun hat.
            event_flags = 0;
        }

        // Handle USB Host events (following ESP-IDF v5.4 patterns)
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_LOGI(ESP32_USB_TAG, "No more USB clients");
            if (usb_host_device_free_all() == ESP_OK) {
                ESP_LOGI(ESP32_USB_TAG, "All devices freed");
                has_clients = false;
            } else {
                ESP_LOGI(ESP32_USB_TAG, "Waiting for devices to be freed");
                has_devices = true;
            }
        }
        
        // ALL_FREE feuert, sobald usbh kein Geraet mehr fuehrt (usbh.c:607,622-627 ->
        // usb_host.c:347-353) -- voellig unabhaengig davon, ob je ein Client
        // abgemeldet wurde. Frueher wurde das Flag verworfen, wenn kein NO_CLIENTS
        // vorausging; der Erholungszyklus wartet aber genau darauf.
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) {
            ESP_LOGI(ESP32_USB_TAG, "All devices freed");
            transport->all_free_seen_.store(true, std::memory_order_release);
            
            // Das Verlassen der Schleife bleibt an den NO_CLIENTS-Pfad gebunden:
            // has_devices wird ausschliesslich dort gesetzt. Ein einzelnes ALL_FREE
            // bedeutet nur "kein Geraet mehr angesteckt" und wuerde die Bibliothek
            // sonst mitten im Erholungszyklus deinstallieren.
            if (has_devices) {
                has_clients = false;
            }
        }

        // Erholungsstufe 3, unmittelbar nach der Rueckkehr aus handle_events(). Hier und
        // nirgends sonst: die Ereignisschleife hat gerade geleert, event_pending ist
        // damit mit hoher Wahrscheinlichkeit 0, und nur dann fuehrt hcd_port_command()
        // das Port-Kommando ueberhaupt aus (hcd_dwc.c:1457). Aus einem fremden Task
        // gerufen waere der Ausgang dieses Rennens assert(ret == ESP_OK) (hub.c:666).
        transport->service_port_power_cycle();
    }

    // Cleanup USB Host library
    ESP_LOGI(ESP32_USB_TAG, "Uninstalling USB Host library");
    usb_host_uninstall();
    
    ESP_LOGI(ESP32_USB_TAG, "USB Host Library task ending");
    vTaskDelete(nullptr);
}

void Esp32UsbTransport::usb_client_task(void* arg) {
    Esp32UsbTransport* transport = static_cast<Esp32UsbTransport*>(arg);
    
    ESP_LOGI(ESP32_USB_TAG, "USB client task started");
    
    while (transport->usb_tasks_running_.load()) {
        if (transport->device_.client_hdl) {
            // Use shorter timeout for more responsive event processing
            esp_err_t ret = usb_host_client_handle_events(transport->device_.client_hdl, timing::USB_CLIENT_EVENT_TIMEOUT_MS);
            
            if (ret == ESP_ERR_TIMEOUT) {
                // Timeout is normal - continue processing
            } else if (ret != ESP_OK) {
                ESP_LOGW(ESP32_USB_TAG, "USB client event handling failed: %s", esp_err_to_name(ret));
                vTaskDelay(pdMS_TO_TICKS(100)); // Brief delay on error
            }

            // Erholungsstufe 2, zwischen zwei usb_host_client_handle_events(). Hier und
            // nirgends sonst: usb_host_interface_release(), usb_host_device_close() und
            // usb_host_device_open() nehmen mux_lock mit portMAX_DELAY, der Release legt
            // dabei gegebenenfalls vTaskDelay(10) ein -- auf dem Loop-Task waere das ein
            // Griff nach dem Task-Watchdog. Der Loop-Task setzt nur die Auftragsflagge.
            //
            // Die Stelle ist zusaetzlich die guenstigste fuer die Vorbedingung: die
            // Completion-Callbacks, die inflight_control_ herunterzaehlen, laufen im
            // Aufruf direkt darueber.
            transport->service_reopen_request();

            // Die Geraetezahl des Host-Stacks fuer den Loop-Task mitnehmen. Sie gehoert
            // in genau diesen Task und nicht dorthin, wo sie gebraucht wird:
            // usb_host_lib_info() nimmt mux_lock mit portMAX_DELAY, und diese Sperre
            // wird andernorts ueber einen unbegrenzten Wartepunkt gehalten
            // (handle_epn_halt_flush() ueber hcd_pipe_command(HALT), usbh.c:523-534 ->
            // hcd_dwc.c:1785). Hier ist ein Warten folgenlos, auf dem Loop-Task waere es
            // eine Watchdog-Panik -- und die ist ein Neustart, den keine
            // Selbstbegrenzung erreicht.
            transport->refresh_device_count();
        } else {
            ESP_LOGD(ESP32_USB_TAG, "No USB client handle available");
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        
        // Small delay to prevent busy-waiting
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    
    ESP_LOGI(ESP32_USB_TAG, "USB client task stopping");
    vTaskDelete(nullptr);
}

} // namespace ups_hid
} // namespace esphome

#endif // USE_ESP32