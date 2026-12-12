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
      "id": "mvwpaqlv-s9lzic",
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
      "id": "mvwpaqlw-ptg3at",
      "name": "READY_SHOOT_1",
      "endPoint": {
        "x": 96.0,
        "y": 108.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 0,
        "endDeg": 270
      },
      "controlPoints": [],
      "color": "#CDBB65",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "mvwpaqly-o6mxn5",
      "name": "PICKUP_Y_FLOWER",
      "endPoint": {
        "x": 134.125,
        "y": 96.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 270,
        "endDeg": 0
      },
      "controlPoints": [],
      "color": "#5DDADA",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "mvwpaqlz-z5o6cv",
      "name": "READY_SHOOT_2",
      "endPoint": {
        "x": 96.0,
        "y": 108.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 0,
        "endDeg": 270
      },
      "controlPoints": [],
      "color": "#6C8598",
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
      "id": "mvwpaqlu-r2qm3y",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqlv-s9lzic"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqlw-ptg3at"
    },
    {
      "kind": "wait",
      "id": "mvwpaqlx-xo60ft",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqly-o6mxn5"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqlz-z5o6cv"
    },
    {
      "kind": "wait",
      "id": "mvwpaqm0-syt05c",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    }
  ]
}
