#include <Arduino.h>
#include <math.h>
#include "LineFollowing.h"

struct TestCase {
    const char* name;
    float sensors[6];
    bool expectedDetected;
    float expectedError;
    float expectedSteering;
};

const float Kp = 0.2f;

const TestCase tests[] = {
    {"Far left",     {1,0,0,0,0,0}, true,  -5.0f, -1.0f},
    {"Left edge",    {1,1,0,0,0,0}, true,  -4.0f, -0.8f},
    {"Slight left",  {0,1,1,0,0,0}, true,  -2.0f, -0.4f},
    {"Centre",       {0,0,1,1,0,0}, true,   0.0f,  0.0f},
    {"Slight right", {0,0,0,1,1,0}, true,   2.0f,  0.4f},
    {"Right edge",   {0,0,0,0,1,1}, true,   4.0f,  0.8f},
    {"Far right",    {0,0,0,0,0,1}, true,   5.0f,  1.0f},
    {"Wide left",    {0,1,1,1,0,0}, true,  -1.0f, -0.2f},
    {"Wide right",   {0,0,0,1,1,1}, true,   3.0f,  0.6f},
    {"Partial line", {0,0,0.25f,0.75f,0,0},
                                     true, 0.5f, 0.1f},
    {"Line lost",    {0,0,0,0,0,0}, false, 0.0f, 0.0f}
};

void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.println("Starting line-following tests...");

    int passed = 0;
    const int total = sizeof(tests) / sizeof(tests[0]);

    for (int i = 0; i < total; i++) {
        LineResult result =
            calculateLineFollowing(tests[i].sensors, Kp);

        bool success =
            result.lineDetected == tests[i].expectedDetected &&
            fabsf(result.error - tests[i].expectedError) < 0.01f &&
            fabsf(result.steering - tests[i].expectedSteering) < 0.01f;

        Serial.print(tests[i].name);
        Serial.print(" | ");
        Serial.print(success ? "PASS" : "FAIL");
        Serial.print(" | Error: ");
        Serial.print(result.error, 2);
        Serial.print(" | Steering: ");
        Serial.println(result.steering, 2);

        if (success) passed++;
    }

    Serial.print("RESULT: ");
    Serial.print(passed);
    Serial.print("/");
    Serial.print(total);
    Serial.println(" tests passed");
}

void loop() {
    // No motor commands.
}
