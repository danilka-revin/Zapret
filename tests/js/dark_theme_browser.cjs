'use strict';
const path = require('path');
const assert = require('assert');
const {chromium} = require(path.join(process.env.ZAPRET_THEME_NODE_MODULES, 'playwright-core'));

(async () => {
  const browser = await chromium.launch({executablePath: process.env.ZAPRET_THEME_CHROMIUM,
    args:['--no-sandbox', '--disable-dev-shm-usage'], headless:true});
  try {
    const context = await browser.newContext({viewport:{width:1440,height:900}, colorScheme:'light'});
    const page = await context.newPage();
    await page.route('**/api/**', route => route.fulfill({status:503, contentType:'application/json', body:'{"ok":false}'}));
    const origin = process.argv[2];
    await page.goto(origin + '/index.html', {waitUntil:'domcontentloaded'});
    const rgb = value => value.match(/\d+/g).slice(0,3).map(Number);
    const brightness = value => Math.max(...rgb(value));
    assert(brightness(await page.locator('body').evaluate(el => getComputedStyle(el).backgroundColor)) < 40,
      'console must start dark even with a light system preference');
    assert(brightness(await page.locator('.app > main > header').evaluate(el => getComputedStyle(el).backgroundColor)) < 40,
      'console header must not stay white');
    assert(brightness(await page.locator('.csl-mod input').first().evaluate(el => getComputedStyle(el).color)) > 170,
      'dark console input text must remain legible');
    await page.locator('#btn-theme').click();
    assert(await page.locator('body').evaluate(el => el.classList.contains('light')));
    assert(brightness(await page.locator('body').evaluate(el => getComputedStyle(el).backgroundColor)) > 200);
    await page.reload({waitUntil:'domcontentloaded'});
    assert(await page.locator('body').evaluate(el => el.classList.contains('light')));
    await page.locator('#btn-theme').click();
    assert(await page.locator('body').evaluate(el => el.classList.contains('dark')));

    for (const mode of ['dark','light']) {
      await page.evaluate(value => localStorage.setItem('kiosk_map_theme',value), mode);
      await page.goto(origin + '/navigation.html', {waitUntil:'domcontentloaded'});
      const side = page.locator('.navscreen-side');
      const css = await side.evaluate(el => ({position:getComputedStyle(el).position,
        color:getComputedStyle(el).color, width:el.getBoundingClientRect().width}));
      assert.equal(css.position, 'static', 'console fixed sidebar must not override navigation');
      assert(css.width > 300, 'navigation controls must have normal grid width');
      assert(brightness(css.color) > 170, 'navigation card text must be readable with ' + mode + ' map');
      assert.equal(await page.locator('html').getAttribute('data-map-theme'),mode);
      await page.goto(origin + '/scan.html', {waitUntil:'domcontentloaded'});
      assert.equal(await page.locator('html').getAttribute('data-map-theme'),mode);
      const main = await page.locator('main.scan-layout').evaluate(el => ({
        margin:getComputedStyle(el).marginLeft, color:getComputedStyle(el).backgroundColor}));
      assert.equal(main.margin, '0px', 'scan must not inherit the console sidebar offset');
    }
    // Visit the remaining standalone screens with a light OS preference: no
    // page should unexpectedly revert to a bright body background.
    await page.evaluate(() => { localStorage.setItem('kiosk_theme','red');
      localStorage.setItem('kiosk_map_theme','dark'); localStorage.setItem('rus_slam_theme','dark'); });
    for (const name of ['main','robot','start','monitor','devices','sensors','connections',
                        'map','route','delivery','autonomy']) {
      await page.goto(origin + '/' + name + '.html', {waitUntil:'domcontentloaded'});
      const bodyColor = await page.locator('body').evaluate(el => getComputedStyle(el).backgroundColor);
      assert(brightness(bodyColor) < 75, name + ' has a bright background: ' + bodyColor);
    }
    await page.setViewportSize({width:390,height:844});
    await page.goto(origin + '/navigation.html', {waitUntil:'domcontentloaded'});
    assert.equal(await page.locator('.navscreen-side').evaluate(el => getComputedStyle(el).position),'static');
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth + 2), 'navigation overflows on mobile');
    assert(await page.locator('#nav-estop').count() === 1, 'E-STOP remains present');
    await page.goto(origin + '/scan.html', {waitUntil:'domcontentloaded'});
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth + 2), 'scan overflows on mobile');
    assert(await page.locator('#scan-disable').count() === 1, 'STOP remains present');
    // Real authenticated service/login templates must not rewrite the main
    // screen's red theme to the old incompatible bw identifier.
    if (process.argv[3]) {
      const remote = process.argv[3];
      await page.goto(remote + '/login', {waitUntil:'domcontentloaded'});
      await page.evaluate(() => { localStorage.setItem('kiosk_theme','red'); localStorage.setItem('rc_theme','red'); });
      await page.reload({waitUntil:'domcontentloaded'});
      assert.equal(await page.locator('body').getAttribute('data-theme'),'red');
      const loginButton = page.locator('button[type=submit]');
      await loginButton.hover();
      const colors = await loginButton.evaluate(el => ({fg:getComputedStyle(el).color, bg:getComputedStyle(el).backgroundColor}));
      assert(brightness(colors.bg) - brightness(colors.fg) > 100, 'hovered login button must stay legible');
      await page.locator('input[name=username]').fill('operator');
      await page.locator('input[name=password]').fill('correct-horse-battery');
      await page.locator('button[type=submit]').click();
      await page.goto(remote + '/service', {waitUntil:'domcontentloaded'});
      assert.equal(await page.locator('body').getAttribute('data-theme'),'red');
      assert.equal(await page.evaluate(() => localStorage.getItem('kiosk_theme')),'red');
      await page.locator('#service-themes .theme-card').filter({hasText:'Светлая'}).click();
      assert.equal(await page.locator('body').getAttribute('data-theme'),'light');
      await page.locator('#service-themes .theme-card').filter({hasText:'Чёрно-красный'}).click();
      assert.equal(await page.evaluate(() => localStorage.getItem('kiosk_theme')),'red');
    }
    console.log('browser theme and layout checks passed');
    await context.close();
  } finally { await browser.close(); }
})().catch(err => { console.error(err); process.exit(1); });
