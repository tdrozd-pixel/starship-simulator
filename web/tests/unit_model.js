// Unit tests of the model binding (pure). Run: node web/tests/unit_model.js
import { engineNodeName, plumeNodeName, missingShipNodes, modelOptions } from '../js/modelRig.js';
import { ENGINE_COUNT, ENGINE_LABELS } from '../js/engineLayout.js';

let failed = 0;
function check(ok, name) { if (!ok) { failed++; console.log('FAIL ' + name); } }

const names = Array.from({ length: ENGINE_COUNT }, (_, i) => engineNodeName(i));
check(names.join() === 'engine_SL1,engine_SL2,engine_SL3,engine_RV1,engine_RV2,engine_RV3', 'engine node names');
check(names.every((n, i) => n === 'engine_' + ENGINE_LABELS[i]), 'node names follow the engine labels');
check(plumeNodeName(3) === 'fx_plume_engine_RV1', 'plume node name');
check(missingShipNodes(() => true).length === 0, 'complete model');
check(missingShipNodes((n) => n !== 'hull' && n !== 'engine_SL2').join() === 'hull,engine_SL2', 'missing nodes listed');
check(modelOptions('').ship === true && modelOptions('').boosterPad === false, 'default: ship model, no booster');
check(modelOptions('?model=off').ship === false, 'model=off keeps the procedural ship');
check(modelOptions('?booster=pad&debug=1').boosterPad === true, 'booster=pad');
check(modelOptions('?booster=1').boosterPad === false, 'other booster values ignored');

console.log(failed ? failed + ' model tests failed' : 'unit_model: all passed');
if (failed) throw new Error('unit_model failed');
