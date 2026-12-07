/* Показание угла колеса для отображения. `angle` — оценка контроллера по шагам;
 * `encAngle` — отдельное измерение энкодера из того же кадра телеметрии (fw30).
 * Никогда не использовать этот выбор в решениях по рулению, watchdog, full-zero
 * или навигации — это только для подписи на экране. */
(function () {
  'use strict';
  if (window.RCWheelAngle) return;
  const number = value => typeof value === 'number' && Number.isFinite(value);
  function read(motor, fresh = true) {
    if (!fresh || !motor || motor.online !== true) {
      return {value: null, source: 'unknown', label: 'нет свежих данных'};
    }
    const encOn = motor.enc === true || motor.pot === true;
    const encMode = motor.encMode === true || motor.potMode === true;
    const encAngle = number(motor.encAngle) ? motor.encAngle : motor.potAngle;
    if (motor.firmware >= 26 && encOn && encMode &&
        motor.homed === true && !motor.calibrating && motor.fullZeroFault === false && number(encAngle) &&
        Math.abs(encAngle) <= 180) {
      return {value: encAngle, source: 'enc', label: 'энкодер KY-040'};
    }
    const value = number(motor.angle) ? motor.angle : null;
    if (value === null) return {value: null, source: 'unknown', label: 'нет угла'};
    const reason = encMode === false ? 'доводка выключена'
      : !encOn ? 'энкодер не откалиброван'
      : motor.firmware < 26 ? 'нужна fw26+ для угла с датчика'
      : 'нет достоверного угла с энкодера';
    return {value, source: 'steps', label: 'по шагам · ' + reason};
  }
  window.RCWheelAngle = {read};
})();
