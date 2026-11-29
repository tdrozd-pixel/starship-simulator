// The GNC console's binding of screen widgets to telemetry: the kit dictionary and formatter
// (console/dictionary.js, console/paramFormat.js) with the GNC derived quantities and formats. Pure
// module. Paths: "navigation.altitude", "guidance_control.engines[1].pitch",
// "fsw_status.flags.enginesOn", or "derived.tilt" (computed by gncModel, not a dictionary field).
import * as TABLES from '../console/telemetry.generated.js';
import { createDictionary } from '../console/dictionary.js';
import { createParamFormatter } from '../console/paramFormat.js';
import { APID_NAMES, NUM_ENGINES } from './gncPackets.js';
import { formatLatitude, formatLongitude } from './gncModel.js';

// Derived quantities: name -> unit. The value is model.text[name] from gncModel.buildModel.
export const DERIVED = {
  tilt: 'deg', roll: 'deg', throttle: '%', attX: 'deg', attY: 'deg', attZ: 'deg',
  rawEast: 'm', rawNorth: 'm', rawDist: 'm', rawBearing: 'deg', navEast: 'm', navNorth: 'm', navDist: 'm',
  gnssAge: 's', attErrMag: 'deg',
  gnssInnovMag: 'm', gnssUpdAge: 's', altUpdAge: 's',
  predTtg: 's', predTtgSp: 's', predEast: 'm', predNorth: 'm', predMiss: 'm', predMissSp: 'm', predGo: '',
  gimCmdPct: '%', gimMeasPct: '%', gimErr: 'deg', thrCmd: '%', thrAct: '%', thrDev: 'pp', thrSpread: 'pp', rvacStatus: '',
  // Boolean lamps (model.lamps[name], arrays per engine for the indexed ones).
  diffThrottle: '', gimWarn: '', gimLimit: '', thrMax: '', engInvalid: '', predNoGo: '',
  gnssStaleAmber: '', gnssStaleRed: '', altStaleAmber: '', altStaleRed: '',
  // Catch: mirrored funnel edge (stored column, chart only), lateral side text and the NO-GO lamp.
  negLateralLimit: 'm', catchSide: '', catchNoGo: '',
};
// Derived names that carry one value per engine ("derived.gimCmdPct[1]").
export const DERIVED_PER_ENGINE = ['gimCmdPct', 'gimMeasPct', 'gimErr', 'thrCmd', 'thrAct', 'thrDev', 'gimWarn', 'gimLimit', 'thrMax', 'engInvalid'];

export const dictionary = createDictionary(TABLES, {
  apidNames: APID_NAMES,
  derived: { units: DERIVED, indexed: Object.fromEntries(DERIVED_PER_ENGINE.map((n) => [n, NUM_ENGINES])) },
});

const indexed = (v, p) => (p.index !== null && v !== undefined ? v[p.index] : v);
export const params = createParamFormatter(dictionary, {
  derivedText: (model, p) => indexed(model.text[p.key], p),
  derivedLamp: (model, p) => !!indexed(model.lamps[p.key], p),
  formats: { lat: formatLatitude, lon: formatLongitude },
});

export const { parseParam, isValidParam, resolveParam } = dictionary;
export const { formatParam, paramUnit } = params;
