#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>

// Exoskeleton fake data
float joint_angle  = 45.0;
float motor_speed  = 120.0;
float battery_volt = 7.4;

BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;

// BLE Service and Characteristic UUIDs
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// Connection callbacks
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("Phone Connected!");
  }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("Phone Disconnected!");
    // Restart advertising so phone can reconnect
    pServer->getAdvertising()->start();
  }
};

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Starting BLE...");

  // Initialize BLE
  BLEDevice::init("Exo-Monitor");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  // Create service
  BLEService* pService = pServer->createService(SERVICE_UUID);

  // Create characteristic
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );

  // Start service
  pService->start();

  // Start advertising
  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("BLE Started! Device name: Exo-Monitor");
  Serial.println("Open nRF Connect on your phone and scan!");
}

void loop() {
  // Simulate changing sensor values
  joint_angle  = 45.0 + 30.0 * sin(millis() / 1000.0);
  motor_speed  = 100.0 + 50.0 * cos(millis() / 800.0);
  battery_volt = 7.4 - (millis() / 10000000.0);

  if (deviceConnected) {
    // Send data as string
    String data = "Angle:" + String(joint_angle, 1) +
                  " Speed:" + String(motor_speed, 1) +
                  " Batt:" + String(battery_volt, 2);

    pCharacteristic->setValue(data.c_str());
    pCharacteristic->notify();

    Serial.println(data);
    delay(500);
  }
}