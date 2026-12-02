const assert = require('node:assert/strict');
const test = require('node:test');
const StewartRobot = require('../stewart-core.js');

function near(actual, expected) {
  assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

function gap(first, second) {
  return Math.hypot(...first.map((part, axis) => part - second[axis]));
}

test('the neutral Stewart pose closes all six legs at distinct paired mounts', () => {
  const result = StewartRobot.evaluate(StewartRobot.homePose);
  assert.equal(result.kind, 'valid');
  assert.equal(result.legs.length, 6);
  assert.equal(result.baseOutline.length, 6);
  assert.equal(result.platformOutline.length, 6);
  assert.equal(new Set(result.legs.map(leg => leg.base.join(','))).size, 6);
  assert.equal(new Set(result.legs.map(leg => leg.mount.join(','))).size, 6);
  const expected = Math.sqrt(250 ** 2 + 150 ** 2 + 95 ** 2 - 2 * 150 * 95 * Math.cos(Math.PI / 5));
  for (const leg of result.legs) {
    near(leg.length, expected);
    near(leg.base[2], 0);
    near(leg.mount[2], 250);
    assert.equal(leg.withinStroke, true);
  }
});

test('moving and rotating the upper plate preserves mount spacing and each leg joins its own anchors', () => {
  const position = [18, -21, 260];
  const yaw = 15;
  const neutral = StewartRobot.evaluate();
  const yawed = StewartRobot.evaluate([...position, 0, 0, yaw]);
  const tilted = StewartRobot.evaluate([...position, 15, -11, yaw]);
  assert.equal(yawed.kind, 'valid');
  assert.equal(tilted.kind, 'valid');
  const c = Math.cos(yaw * Math.PI / 180), s = Math.sin(yaw * Math.PI / 180);
  for (const [index, leg] of neutral.legs.entries()) {
    const [x, y] = leg.mount;
    near(yawed.legs[index].mount[0], position[0] + c * x - s * y);
    near(yawed.legs[index].mount[1], position[1] + s * x + c * y);
    near(yawed.legs[index].mount[2], position[2]);
    const next = (index + 1) % neutral.legs.length;
    near(gap(tilted.legs[index].mount, tilted.legs[next].mount), gap(leg.mount, neutral.legs[next].mount));
    near(tilted.legs[index].length, gap(tilted.legs[index].base, tilted.legs[index].mount));
    assert.deepEqual(tilted.legs[index].base, leg.base);
  }
  assert.ok(new Set(tilted.legs.map(leg => leg.length.toFixed(6))).size > 1);
  assert.notDeepEqual(tilted.platformOutline, yawed.platformOutline);
});

test('the Stewart inverse solution rejects overextended or impossible poses', () => {
  const high = StewartRobot.evaluate([0, 0, 350, 0, 0, 0]);
  const low = StewartRobot.evaluate([0, 0, 160, 0, 0, 0]);
  const tipped = StewartRobot.evaluate([0, 0, 280, 30, 30, 0]);
  assert.equal(high.kind, 'unreachable');
  assert.equal(low.kind, 'unreachable');
  assert.equal(tipped.kind, 'unreachable');
  assert.ok(high.legs.every(leg => leg.length > StewartRobot.stroke[1] && !leg.withinStroke));
  assert.ok(low.legs.every(leg => leg.length < StewartRobot.stroke[0] && !leg.withinStroke));
  assert.ok(tipped.legs.some(leg => leg.withinStroke));
  assert.ok(tipped.legs.some(leg => !leg.withinStroke));
});

test('the six length responses at home distinguish all six pose coordinates', () => {
  const orthonormal = [];
  const step = 0.0001;
  for (const [axis] of StewartRobot.homePose.entries()) {
    const lower = StewartRobot.homePose.slice(), higher = StewartRobot.homePose.slice();
    lower[axis] -= step;
    higher[axis] += step;
    const lowerLegs = StewartRobot.evaluate(lower).legs;
    let column = StewartRobot.evaluate(higher).legs.map((leg, index) =>
      (leg.length - lowerLegs[index].length) / (2 * step)
    );
    for (const unit of orthonormal) {
      const component = column.reduce((sum, value, index) => sum + value * unit[index], 0);
      column = column.map((value, index) => value - component * unit[index]);
    }
    const independentChange = Math.hypot(...column);
    assert.ok(independentChange > 0.01, `pose coordinate ${axis} is singular at home`);
    orthonormal.push(column.map(value => value / independentChange));
  }
});

test('the sampled Stewart workspace obeys leg strokes at the indicated orientation', () => {
  const orientation = [14, -12, 25];
  const space = StewartRobot.workspace([0, 0, 250, ...orientation]);
  assert.equal(space.kind, 'sampled');
  for (let axis = 0; axis < 3; axis++) {
    assert.ok(new Set(space.points.map(point => point[axis])).size > 2);
  }
  for (const center of space.points) {
    assert.equal(StewartRobot.evaluate([...center, ...orientation]).kind, 'valid');
  }
});
