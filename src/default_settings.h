#pragma once
// Factory settings: the user's S3 no. 1, read over USB on 2026-12-11.
// Same format as the stored settings. "lim" are the end points of the user's gimbal. The Wi-Fi
// password is left out, see Settings::apPass.
static const char kDefaultSettings[] = R"json({
"ver":4,
"pan":{"ch":1,"inv":false,"dz":0.05,"expo":1.3,"sens":1},
"tilt":{"ch":2,"inv":false,"dz":0.05,"expo":1.4,"sens":1.05},
"zoom":{"ch":0,"inv":false,"dz":0.09,"expo":1.4,"sens":1},
"ramp":0,
"hz":50,
"spd":[30,60,100],
"tele":200,
"fast":true,
"fdps":240,
"soft":0.2,
"led":false,
"lim":[-48,225,-44,115],
"cal":[[174,993,1810],[174,992,1810],[174,977,1810],[190,1020,1810],[174,992,1810],[174,992,1810],[174,992,1810],[174,992,1810],[174,992,1810],[174,992,1810],[172,992,1811],[172,992,1811],[172,992,1811],[172,992,1811],[172,992,1811],[172,992,1811]],
"switches":[{"ch":9,"pos":2,"act":[0,8,8]},{"ch":6,"pos":3,"act":[7,6,5]},{"ch":7,"pos":3,"act":[1,2,3]},{"ch":3,"pos":3,"act":[10,0,11]},{"ch":10,"pos":1,"act":[13,12,0]},{"ch":8,"pos":2,"act":[15,14,14]}],
"apSsid":"Osmo-RC-Setup"
})json";
