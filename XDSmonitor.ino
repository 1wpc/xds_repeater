#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEClient.h>
#include <BLEScan.h>

// The remote service we wish to connect to.
static BLEUUID serviceUUID((uint16_t)0x1828);  // Cycling Power Service
// The characteristic of the remote service we are interested in.
static BLEUUID charUUID((uint16_t)0x2A63);     // Cycling Power Measurement

static boolean doConnect = false;
static boolean connected = false;
static boolean doScan = false;
static BLERemoteCharacteristic* pRemoteCharacteristic;
static BLEAdvertisedDevice* myDevice;

// ---- 功率数据 ----
int totalPower = 0;
int leftPower = 0;
int rightPower = 0;
int angle = 0;
int cadence = 0;
int errorCode = 0;

// ---- 工具函数 ----
int getUnsignedValue(uint8_t* data, int offset) {
  return (data[offset] & 0xFF) | ((data[offset + 1] & 0xFF) << 8);
}
int getSignedValue(uint8_t* data, int offset) {
  int value = (data[offset] & 0xFF) | ((data[offset + 1] & 0xFF) << 8);
  if (value & 0x8000) value -= 0x10000;
  return value;
}

// ---- Notify 回调 ----
static void notifyCallback(
  BLERemoteCharacteristic* pBLERemoteCharacteristic,
  uint8_t* data, size_t length, bool isNotify) {
  
  if (length >= 11) {
    totalPower = getUnsignedValue(data, 0);
    leftPower  = getSignedValue(data, 2);
    rightPower = getSignedValue(data, 4);
    angle      = getSignedValue(data, 6);
    cadence    = getUnsignedValue(data, 8);
    errorCode  = data[10] & 0xFF;

    // 输出到串口
    Serial.printf("Total: %d W, Left: %d W, Right: %d W, Angle: %d deg, Cadence: %d rpm, Error: %d\n", 
                  totalPower, leftPower, rightPower, angle, cadence, errorCode);
  }
}

// ---- 客户端回调 ----
class MyClientCallback : public BLEClientCallbacks {
  void onConnect(BLEClient* pclient) {
    Serial.println("BLE Connected");
  }
  void onDisconnect(BLEClient* pclient) {
    connected = false;
    doScan = true;  // 触发重新扫描
    Serial.println("Disconnected, will retry...");
  }
};

bool connectToServer() {
  Serial.print("Forming a connection to ");
  Serial.println(myDevice->getAddress().toString().c_str());

  BLEClient* pClient = BLEDevice::createClient();
  Serial.println(" - Created client");

  pClient->setClientCallbacks(new MyClientCallback());

  // Connect to the remote BLE Server.
  pClient->connect(myDevice);  // if you pass BLEAdvertisedDevice instead of address, it will be recognized type of peer device address (public or private)
  Serial.println(" - Connected to server");
  pClient->setMTU(517); //set client to request maximum MTU from server (default is 23 otherwise)

  // Obtain a reference to the service we are after in the remote BLE server.
  BLERemoteService* pRemoteService = pClient->getService(serviceUUID);
  if (pRemoteService == nullptr) {
    Serial.print("Failed to find our service UUID: ");
    Serial.println(serviceUUID.toString().c_str());
    pClient->disconnect();
    return false;
  }
  Serial.println(" - Found our service");

  // Obtain a reference to the characteristic in the service of the remote BLE server.
  pRemoteCharacteristic = pRemoteService->getCharacteristic(charUUID);
  if (pRemoteCharacteristic == nullptr) {
    Serial.print("Failed to find our characteristic UUID: ");
    Serial.println(charUUID.toString().c_str());
    pClient->disconnect();
    return false;
  }
  Serial.println(" - Found our characteristic");

  // Read the value of the characteristic.
  if (pRemoteCharacteristic->canRead()) {
    String value = pRemoteCharacteristic->readValue();
    Serial.print("The characteristic value was: ");
    Serial.println(value.c_str());
  }

  // Subscribe to notifications/indications and enable CCCD
  if (pRemoteCharacteristic->canNotify() || pRemoteCharacteristic->canIndicate()) {
    Serial.print("Characteristic properties - Notify: ");
    Serial.print(pRemoteCharacteristic->canNotify());
    Serial.print(", Indicate: ");
    Serial.println(pRemoteCharacteristic->canIndicate());

    pRemoteCharacteristic->registerForNotify(notifyCallback);

    // Explicitly enable notifications or indications via CCCD (0x2902)
    BLERemoteDescriptor* cccd = pRemoteCharacteristic->getDescriptor(BLEUUID((uint16_t)0x2902));
    if (cccd != nullptr) {
      uint8_t cccdValue[2] = {0x00, 0x00};
      if (pRemoteCharacteristic->canNotify()) {
        cccdValue[0] = 0x01; // notifications
      } else if (pRemoteCharacteristic->canIndicate()) {
        cccdValue[0] = 0x02; // indications
      }
      Serial.print("Writing CCCD to enable ");
      Serial.println(cccdValue[0] == 0x01 ? "Notify" : "Indicate");
      cccd->writeValue(cccdValue, 2, true);
    } else {
      Serial.println("Warning: CCCD (0x2902) descriptor not found.");
    }
  } else {
    Serial.println("Characteristic does not support notify/indicate.");
  }

  connected = true;
  return true;
}

/**
 * Scan for BLE servers and find the first one that advertises the service we are looking for.
 */
class MyAdvertisedDeviceCallbacks: public BLEAdvertisedDeviceCallbacks {
 /**
   * Called for each advertising BLE server.
   */
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    Serial.print("BLE Advertised Device found: ");
    Serial.println(advertisedDevice.toString().c_str());

    // We have found a device, let us now see if it contains the service we are looking for.
    if (advertisedDevice.haveServiceUUID() && advertisedDevice.isAdvertisingService(serviceUUID)) {

      BLEDevice::getScan()->stop();
      myDevice = new BLEAdvertisedDevice(advertisedDevice);
      doConnect = true;
      doScan = true;

    } // Found our server
  } // onResult
}; // MyAdvertisedDeviceCallbacks

void setup() {
  Serial.begin(115200);
  Serial.println("Starting Arduino BLE Client application...");

  BLEDevice::init("");

  // Retrieve a Scanner and set the callback we want to use to be informed when we
  // have detected a new device.  Specify that we want active scanning and start the
  // scan to run for 5 seconds.
  BLEScan* pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  pBLEScan->setInterval(1349);
  pBLEScan->setWindow(449);
  pBLEScan->setActiveScan(true);
  pBLEScan->start(5, false);
}

// This is the Arduino main loop function.
void loop() {

  // If the flag "doConnect" is true then we have scanned for and found the desired
  // BLE Server with which we wish to connect.  Now we connect to it.  Once we are 
  // connected we set the connected flag to be true.
  if (doConnect == true) {
    if (connectToServer()) {
      Serial.println("We are now connected to the BLE Server.");
    } else {
      Serial.println("We have failed to connect to the server; there is nothing more we will do.");
    }
    doConnect = false;
  }

  // If we are connected to a peer BLE Server, update the characteristic each time we are reached
  // with the current time since boot.
  if (connected) {
    // Connected and waiting for data
  } else if (doScan) {
    BLEDevice::getScan()->start(0);  // this is just example to start scan after disconnect, most likely there is better way to do it in arduino
  }

  delay(1000); // Delay a second between loops.
}