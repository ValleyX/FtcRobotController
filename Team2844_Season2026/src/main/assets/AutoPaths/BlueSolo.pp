{
  "startPoint": {
    "x": 81.875,
    "y": 137.0,
    "heading": "linear",
    "startDeg": 0.0,
    "endDeg": 0.0,
    "locked": false
  },
  "lines": [
    {
      "id": "mvwpaqm2-xlv3zj",
      "name": "TO_GARDEN",
      "endPoint": {
        "x": 134.125,
        "y": 137.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 0,
        "endDeg": 0
      },
      "controlPoints": [],
      "color": "#C9D7AD",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "mvwpaqm3-e6ozyw",
      "name": "UNDERPASS_TO_MIDDLE",
      "endPoint": {
        "x": 82.0,
        "y": 112.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 0,
        "endDeg": 15.2
      },
      "controlPoints": [
        {
          "x": 82.0,
          "y": 122.0
        }
      ],
      "color": "#CDBB65",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "mvwpaqm4-l3a19i",
      "name": "UNDERPASS_FROM_MIDDLE",
      "endPoint": {
        "x": 82.0,
        "y": 24.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 15.2,
        "endDeg": 45
      },
      "controlPoints": [
        {
          "x": 82.0,
          "y": 107.0
        }
      ],
      "color": "#5DDADA",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "isChain": true
    },
    {
      "id": "mvwpaqm6-5ccqtr",
      "name": "PICKUP_X_FLOWER",
      "endPoint": {
        "x": 96.0,
        "y": 9.875,
        "heading": "linear",
        "reverse": false,
        "startDeg": 45,
        "endDeg": 270
      },
      "controlPoints": [],
      "color": "#6C8598",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "mvwpaqm7-n4c0ua",
      "name": "SHOOT_AGAIN",
      "endPoint": {
        "x": 82.0,
        "y": 24.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 270,
        "endDeg": 45
      },
      "controlPoints": [],
      "color": "#ACBB7A",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "wait",
      "id": "mvwpaqm1-lfxz8m",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqm2-xlv3zj"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqm3-e6ozyw"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqm4-l3a19i",
      "isChain": true
    },
    {
      "kind": "wait",
      "id": "mvwpaqm5-ztlqen",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqm6-5ccqtr"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqm7-n4c0ua"
    },
    {
      "kind": "wait",
      "id": "mvwpaqm8-puz64g",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    }
  ]
}
