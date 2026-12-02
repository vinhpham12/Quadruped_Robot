const radians = degrees => degrees * Math.PI / 180;
const sub = ([ax, ay], [bx, by]) => [ax - bx, ay - by];
const cross = ([ax, ay], [bx, by]) => ax * by - ay * bx;
const distance = (a, b) => Math.hypot(...sub(a, b));
const angle = (a, b) => Math.atan2(cross(a, b), a[0] * b[0] + a[1] * b[1]);

function rotate(point, center, theta) {
  const [x, y] = sub(point, center);
  const c = Math.cos(theta), s = Math.sin(theta);
  return [center[0] + c * x - s * y, center[1] + s * x + c * y];
}

function intersect(pivot, pin, homePivot, homePin, homeEnd) {
  const branch = cross(sub(homePin, homePivot), sub(homeEnd, homePivot));
  const radius = distance(homeEnd, homePivot);
  const rodLength = distance(homeEnd, homePin);
  const [dx, dy] = sub(pin, pivot);
  const separation = Math.hypot(dx, dy);
  if (Math.abs(branch) <= 1e-12 || separation <= Math.abs(radius - rodLength)
      || separation >= radius + rodLength) {
    throw new Error('Thanh truyền không thể khép ở góc này.');
  }
  const along = (radius ** 2 - rodLength ** 2 + separation ** 2) / (2 * separation);
  const across = Math.sign(branch) * Math.sqrt(Math.max(0, radius ** 2 - along ** 2));
  return [pivot[0] + (along * dx - across * dy) / separation,
    pivot[1] + (along * dy + across * dx) / separation];
}

export function solveLinkage({ legs, bounds }, commands) {
  const values = {};
  function setAngle(name, value) {
    const [lower, upper] = bounds[name];
    if (!(value >= lower - 1e-10 && value <= upper + 1e-10)) {
      throw new Error(`${name} vượt giới hạn góc.`);
    }
    values[name] = value;
    return value;
  }
  for (const [leg, { pins, servoSign }] of Object.entries(legs)) {
    for (const index of [1, 2, 3]) {
      const name = `Joint${index}_${leg}`;
      setAngle(name, radians(commands[name] ?? 0));
    }
    const [thighPivot, servoPivot, homeCrankPin, homeDriveEnd, homeRockerPin, homeKnee, homeKneeEnd] = pins;
    const thigh = values[`Joint2_${leg}`];
    const servo = servoSign * values[`Joint3_${leg}`];
    const crankPin = rotate(homeCrankPin, servoPivot, servo);
    const driveEnd = intersect(thighPivot, crankPin, thighPivot, homeCrankPin, homeDriveEnd);
    const rocker = angle(sub(homeDriveEnd, thighPivot), sub(driveEnd, thighPivot));
    const rockerPin = rotate(homeRockerPin, thighPivot, rocker);
    const knee = rotate(homeKnee, thighPivot, thigh);
    const kneeEnd = intersect(knee, rockerPin, homeKnee, homeRockerPin, homeKneeEnd);
    const passive = {
      RockerJoint: rocker,
      DriveRodJoint: angle(sub(homeDriveEnd, homeCrankPin), sub(driveEnd, crankPin)) - servo,
      KneeRodJoint: angle(sub(homeKneeEnd, homeRockerPin), sub(kneeEnd, rockerPin)) - rocker,
      KneeJoint: angle(sub(homeKneeEnd, homeKnee), sub(kneeEnd, knee)) - thigh,
    };
    for (const [name, value] of Object.entries(passive)) {
      setAngle(`${name}_${leg}`, Math.atan2(Math.sin(value), Math.cos(value)));
    }
  }
  return values;
}
