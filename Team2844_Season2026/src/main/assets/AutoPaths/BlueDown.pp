{
  "startPoint": {
    "x": 79.0,
    "y": 9.875,
    "heading": "linear",
    "startDeg": 270.0,
    "endDeg": 270.0,
    "locked": false
  },
  "lines": [
    {
      "id": "mvwpaqlo-y6net9",
      "name": "READY_SHOOT",
      "endPoint": {
        "x": 96.0,
        "y": 18.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 270,
        "endDeg": 90
      },
      "controlPoints": [],
      "color": "#C9D7AD",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "mvwpaqlr-fur2up",
      "name": "PICKUP_X_FLOWER",
      "endPoint": {
        "x": 96.0,
        "y": 9.875,
        "heading": "linear",
        "reverse": false,
        "startDeg": 270,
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
      "id": "mvwpaqls-owfyn9",
      "name": "BACK_TO_SHOOT",
      "endPoint": {
        "x": 96.0,
        "y": 18.0,
        "heading": "linear",
        "reverse": false,
        "startDeg": 270,
        "endDeg": 90
      },
      "controlPoints": [],
      "color": "#5DDADA",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "mvwpaqlo-y6net9"
    },
    {
      "kind": "wait",
      "id": "mvwpaqlp-4ja9ev",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    },
    {
      "kind": "wait",
      "id": "mvwpaqlq-qsyzyb",
      "name": "TURN_TO_FLOWER",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "TURN_TO_FLOWER"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqlr-fur2up"
    },
    {
      "kind": "path",
      "lineId": "mvwpaqls-owfyn9"
    },
    {
      "kind": "wait",
      "id": "mvwpaqlt-s5bpkb",
      "name": "SHOOT",
      "durationMs": 0,
      "locked": false,
      "_linkedName": "SHOOT"
    }
  ]
}
