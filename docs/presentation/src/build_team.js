// 스마트팩토리 모바일 매니퓰레이터 중간 발표 (팀 전체). node build_team.js <out.pptx>
const fs = require('fs');
const path = require('path');
const pptxgen = require('pptxgenjs');
const JSZip = require('jszip');

const OUT = process.argv[2];
const IMG = path.join(__dirname, 'img');
const FONT = 'Malgun Gothic';
const INK = '1A1A1A', GRAY = '6B6B6B', LINE = 'BFBFBF', BRAND = '0B5394', RED = 'C00000';
const W = 13.333, M = 0.6;
const SECTIONS = ['요약', '과제', '구성', '진행', '통합', '다음'];

// 숫자와 단위 사이 줄바꿈 방지
const nb = (s) => s.replace(/(\d) (mm|cm|m|초|회|Hz|rad|°|장|종|가지|건|개)/g, '$1 $2');

function dims(file) {
  const b = fs.readFileSync(file);
  if (b[0] === 0x89) return [b.readUInt32BE(16), b.readUInt32BE(20)];
  let i = 2;
  while (i < b.length) {
    const marker = b[i + 1], len = b.readUInt16BE(i + 2);
    if (marker >= 0xc0 && marker <= 0xc3) return [b.readUInt16BE(i + 7), b.readUInt16BE(i + 5)];
    i += 2 + len;
  }
  throw new Error('size? ' + file);
}

const pres = new pptxgen();
pres.layout = 'LAYOUT_WIDE';
pres.title = '스마트팩토리 모바일 매니퓰레이터 중간 발표';
pres.theme = { headFontFace: FONT, bodyFontFace: FONT };
let page = 0;

function text(slide, t, o) {
  const opts = Object.assign({ fontFace: FONT, fontSize: 15, color: INK, margin: 0, valign: 'top',
    isTextBox: true, lang: 'ko-KR', paraSpaceAfter: 4 }, o);
  if (typeof t === 'string') t = nb(t);
  else t = t.map((r) => Object.assign({}, r, { text: nb(r.text) }));
  slide.addText(t, opts);
}
function hline(slide, x, y, w, color = LINE, width = 0.75) {
  slide.addShape(pres.shapes.LINE, { x, y, w, h: 0, line: { color, width } });
}
function vline(slide, x, y, h, color = LINE) {
  slide.addShape(pres.shapes.LINE, { x, y, w: 0, h, line: { color, width: 0.75 } });
}
function arrow(slide, x, y, w, h = 0, color = INK) {
  slide.addShape(pres.shapes.LINE, { x, y, w, h, line: { color, width: 1.25, endArrowType: 'triangle' } });
}
function img(slide, name, x, y, w, h, opt = {}) {
  const file = path.join(IMG, name);
  const [iw, ih] = dims(file);
  let ww = w, hh = (w * ih) / iw;
  if (h && hh > h) { hh = h; ww = (h * iw) / ih; }
  const xx = opt.center ? x + (w - ww) / 2 : x;
  slide.addImage({ path: file, x: xx, y, w: ww, h: hh, altText: opt.alt || name });
  return { x: xx, y, w: ww, h: hh };
}
function circleNum(slide, n, cx, cy, color = RED, r = 0.17) {
  slide.addShape(pres.shapes.OVAL, { x: cx - r, y: cy - r, w: 2 * r, h: 2 * r, fill: { color }, line: { color } });
  text(slide, String(n), { x: cx - r, y: cy - r, w: 2 * r, h: 2 * r, fontSize: 12, bold: true,
    color: 'FFFFFF', align: 'center', valign: 'middle' });
}
function ring(slide, cx, cy, rx, ry, color = RED) {
  slide.addShape(pres.shapes.OVAL, { x: cx - rx, y: cy - ry, w: 2 * rx, h: 2 * ry,
    fill: { type: 'none' }, line: { color, width: 2.5 } });
}
function base(section, title, opt = {}) {
  const s = pres.addSlide();
  page += 1;
  let x = M;
  SECTIONS.forEach((name, i) => {
    const on = i === section;
    text(s, name, { x, y: 0.22, w: 1.15, h: 0.25, fontSize: 11, bold: on, color: on ? BRAND : '9A9A9A' });
    x += 1.15;
  });
  const tag = opt.appendix ? '부록' : null;
  if (tag) text(s, tag, { x: W - M - 3.5, y: 0.22, w: 3.5, h: 0.25, fontSize: 11, bold: true,
    color: BRAND, align: 'right' });
  hline(s, M, 0.52, W - 2 * M);
  text(s, title, { x: M, y: 0.72, w: W - 2 * M, h: 0.55, fontSize: 28, bold: true });
  text(s, String(page), { x: W - M - 0.5, y: 7.05, w: 0.5, h: 0.25, fontSize: 11, color: GRAY, align: 'right' });
  if (opt.note) text(s, opt.note, { x: M, y: 7.05, w: W - 2 * M - 0.7, h: 0.25, fontSize: 11, color: GRAY });
  return s;
}
function rows(slide, x, y, w, items, o = {}) {
  const labelW = o.labelW || 1.6, rowH = o.rowH || 0.8, fs = o.fontSize || 15;
  items.forEach(([label, body, color], i) => {
    const yy = y + i * rowH;
    hline(slide, x, yy, w);
    text(slide, label, { x, y: yy + 0.12, w: labelW, h: rowH - 0.2, fontSize: fs, bold: true, color: color || INK });
    text(slide, body, { x: x + labelW, y: yy + 0.12, w: w - labelW, h: rowH - 0.2, fontSize: fs });
  });
  hline(slide, x, y + items.length * rowH, w);
}
function chartOpts(extra) {
  return Object.assign({
    barDir: 'col', showValue: true, dataLabelPosition: 'outEnd', dataLabelFontSize: 14,
    dataLabelFontFace: FONT, dataLabelColor: INK, catAxisLabelFontFace: FONT, catAxisLabelFontSize: 13,
    catAxisLabelColor: INK, valAxisHidden: true, valGridLine: { style: 'none' },
    catGridLine: { style: 'none' }, showLegend: false, barGapWidthPct: 60,
    catAxisLineShow: true, catAxisLineColor: LINE, showTitle: true, titleFontFace: FONT,
    titleFontSize: 14, titleColor: INK,
  }, extra);
}

// 1 표지 -------------------------------------------------------------------
{
  const s = pres.addSlide();
  page += 1;
  text(s, '스마트팩토리 모바일 매니퓰레이터', { x: M, y: 1.6, w: 7.3, h: 0.4, fontSize: 18, color: GRAY });
  text(s, '부품을 찾아가 집는 이동 로봇', { x: M, y: 2.1, w: 7.3, h: 0.8, fontSize: 36, bold: true });
  text(s, '중간 발표 (Gazebo 시뮬레이션)', { x: M, y: 2.95, w: 7.3, h: 0.45, fontSize: 19, color: BRAND });
  hline(s, M, 3.7, 6.5);
  text(s, 'A팀  이서연, 전희선, 오원준, 윤다은', { x: M, y: 3.9, w: 6.8, h: 0.35, fontSize: 15 });
  text(s, '2026년 12월', { x: M, y: 4.3, w: 6.5, h: 0.35, fontSize: 15, color: GRAY });
  const r = img(s, 'team_robot_plain.png', 8.2, 0.7, 4.5, 5.9, { center: true, alt: '팀 로봇 Gazebo 모델' });
  text(s, '우리 로봇 (Gazebo 화면)', { x: 8.2, y: r.y + r.h + 0.05, w: 4.5, h: 0.25, fontSize: 11,
    color: GRAY, align: 'center' });
}

// 2 중간 요약 ---------------------------------------------------------------
{
  const s = base(0, '지금까지', { note: '모두 Gazebo 시뮬레이션 결과' });
  text(s, '네 기능 모두 시뮬레이션에서 따로 동작 확인. 하나로 잇는 통합은 브랜치 합치기 단계',
    { x: M, y: 1.45, w: W - 2 * M, h: 0.5, fontSize: 19, bold: true, color: BRAND });
  const cx = [M, M + 2.6, M + 7.6], cw = [2.4, 4.8, W - 2 * M - 7.6];
  ['기능', '한 것', '대표 결과'].forEach((c, i) =>
    text(s, c, { x: cx[i], y: 2.2, w: cw[i], h: 0.3, fontSize: 13, bold: true, color: GRAY }));
  const data = [
    ['이동', '지도 만들기, Nav2 이동, 작업 순서 관리', '부품 앞 목표 12회 모두 도착'],
    ['인식', '부품 4종 모델, 학습 사진 자동 수집, YOLO 검출', '4종 모두 217장 중 217장 검출'],
    ['집기', 'MoveIt2로 팔 경로 계획, 블록 자동 집기', '블록 집어 50 mm 들고 놓기 성공'],
    ['정렬', '집기 전에 카메라로 차체 위치 미세 조정', '20회 모두 1 cm 안'],
  ];
  data.forEach((row, r) => {
    const y = 2.55 + r * 0.82;
    hline(s, M, y, W - 2 * M);
    row.forEach((t, i) => text(s, t, { x: cx[i], y: y + 0.2, w: cw[i] - 0.15, h: 0.5,
      fontSize: i === 2 ? 17 : 15, bold: i !== 1, color: i === 2 ? BRAND : INK }));
  });
  hline(s, M, 2.55 + 4 * 0.82, W - 2 * M);
  text(s, [{ text: '다음  ', options: { bold: true } },
    { text: '이동, 인식, 정렬, 집기를 실제로 이어 붙이는 통합 시험. 집기 반복 시험' }],
  { x: M, y: 6.1, w: W - 2 * M, h: 0.5, fontSize: 16 });
}

// 3 과제 --------------------------------------------------------------------
{
  const s = base(1, '과제', { note: '사진: Ocado warehouse bots, Techwords, CC BY-SA 4.0 (Wikimedia Commons)' });
  const r = img(s, 'Ocado_warehouse_bots.jpg', M, 1.5, 5.4, 4.5, { alt: '창고에서 움직이는 이동 로봇' });
  text(s, '공장, 창고에서 물건을 나르는 이동 로봇', { x: M, y: r.y + r.h + 0.08, w: r.w, h: 0.3, fontSize: 12, color: GRAY });
  const x = 6.55, w = W - M - x;
  text(s, '팔 달린 이동 로봇이 부품 앞까지 가서 집기', { x, y: 1.5, w, h: 0.8, fontSize: 20, bold: true });
  text(s, '모바일 매니퓰레이터 = 바퀴로 움직이는 차체 + 로봇팔', { x, y: 2.3, w, h: 0.35, fontSize: 15, color: GRAY });
  img(s, 'team_parts.png', x, 2.95, w, 1.7, { alt: '부품 4종' });
  rows(s, x, 4.95, w, [
    ['환경', '실물 없이 Gazebo(물리 시뮬레이터)에서 개발, 시험'],
    ['순서', 'block부터 끝까지 성공하면 부품 하나씩 추가'],
  ], { labelW: 1.0, rowH: 0.62 });
}

// 4 로봇 구성 ---------------------------------------------------------------
{
  const s = base(2, '로봇 구성', { note: 'Gazebo 화면' });
  img(s, 'team_robot.png', M, 1.4, 6.6, 5.5, { alt: '로봇 부위 이름' });
  const x = 7.6, w = W - M - x;
  rows(s, x, 1.55, w, [
    ['차체', '바퀴 2개로 앞뒤, 제자리 회전. 옆으로는 못 감'],
    ['라이다', '레이저로 주변 벽까지 거리를 재서 지도, 내 위치 파악'],
    ['로봇팔', 'DOFBOT 5관절과 집게'],
    ['깊이 카메라', '팔 끝에 달림. 사진과 함께 점마다 거리까지'],
  ], { labelW: 1.4, rowH: 0.9 });
  text(s, '부품은 라이다보다 낮아서 라이다에 안 보임. 부품은 카메라로만 찾음', { x, y: 5.4, w, h: 0.7,
    fontSize: 15, bold: true, color: BRAND });
}

// 5 흐름과 역할 -------------------------------------------------------------
{
  const s = base(2, '작업 순서와 역할');
  const steps = [['이동', 'A'], ['카메라 자세', 'B'], ['부품 찾기', 'C'], ['정렬', 'D'], ['집기', 'B']];
  const bw = 2.05, gap = 0.38, y = 2.45;
  // 상태머신 띠
  s.addShape(pres.shapes.RECTANGLE, { x: M, y: 1.5, w: W - 2 * M, h: 0.6, fill: { color: 'FFFFFF' },
    line: { color: INK, width: 1 } });
  text(s, [{ text: '작업 순서 관리 (상태머신, A)  ', options: { bold: true } },
    { text: '단계마다 누가 차체를 움직일지 하나만 고르고, 실패하면 멈춤', options: { color: GRAY } }],
  { x: M + 0.2, y: 1.5, w: W - 2 * M - 0.4, h: 0.6, fontSize: 15, valign: 'middle' });
  steps.forEach(([a, b], i) => {
    const x = M + i * (bw + gap);
    s.addShape(pres.shapes.RECTANGLE, { x, y, w: bw, h: 1.0, fill: { color: 'FFFFFF' }, line: { color: INK, width: 1 } });
    text(s, a, { x, y: y + 0.17, w: bw, h: 0.35, fontSize: 17, bold: true, align: 'center' });
    text(s, b, { x, y: y + 0.57, w: bw, h: 0.3, fontSize: 14, align: 'center', color: BRAND, bold: true });
    if (i < steps.length - 1) arrow(s, x + bw + 0.05, y + 0.5, gap - 0.1);
  });
  const y2 = 3.95;
  rows(s, M, y2, W - 2 * M, [
    ['A 이서연', '공통 약속 문서, 지도와 Nav2 이동, 작업 순서 관리'],
    ['B 전희선', '로봇팔과 카메라를 차체에 통합, MoveIt2 팔 경로 계획, 자동 집기'],
    ['C 오원준', '부품 모델과 학습 사진, YOLO로 부품 찾기, 검출 속도'],
    ['D 윤다은', 'Nav2가 멈춘 뒤 차체 위치를 카메라로 미세 조정'],
  ], { labelW: 1.6, rowH: 0.58 });
}

// 6 위치 아는 방법 ----------------------------------------------------------
{
  const s = base(2, '로봇이 부품 위치를 아는 방법',
    { note: '사진: Detected with YOLO, MTheiler / Intel RealSense D435, Marc Auledas, 모두 CC BY-SA 4.0 (Wikimedia Commons)' });
  const a = img(s, 'Detected_with_YOLO_Schreibtisch_mit_Objekten.jpg', M, 1.5, 6.0, 3.9, { alt: 'YOLO 검출 예시' });
  text(s, [{ text: 'YOLO ', options: { bold: true } }, { text: '사진 속 물체를 네모 박스로 찾는 프로그램' }],
    { x: M, y: a.y + a.h + 0.12, w: a.w, h: 0.4, fontSize: 15 });
  const x2 = 7.25;
  const b = img(s, 'Intel_Realsense_depth_camera_D435.jpg', x2, 1.5, 2.6, 3.9, { alt: '깊이 카메라' });
  text(s, [{ text: '깊이 카메라 ', options: { bold: true } }, { text: '화면 점마다 거리까지 재는 카메라' }],
    { x: x2, y: b.y + b.h + 0.12, w: 5.4, h: 0.4, fontSize: 15 });
  text(s, '박스 중심\n+ 그 점의 거리\n= 차체 기준 부품 위치', { x: x2 + b.w + 0.35, y: 2.6,
    w: W - M - (x2 + b.w + 0.35), h: 1.6, fontSize: 17, bold: true, color: BRAND });
  hline(s, M, 6.15, W - 2 * M);
  text(s, '이 위치를 보고 차체를 맞추고, 팔로 집음', { x: M, y: 6.3, w: W - 2 * M, h: 0.4, fontSize: 15, color: GRAY });
}

// 7 A 이동 ------------------------------------------------------------------
{
  const s = base(3, '이동: 지도 만들고 부품 앞까지', {});
  const r = img(s, 'team_map.png', M, 1.45, 4.9, 4.9, { alt: '라이다로 만든 시험 방 지도' });
  text(s, '라이다로 만든 시험 방 지도', { x: M, y: r.y + r.h + 0.05, w: r.w, h: 0.3, fontSize: 12, color: GRAY, align: 'center' });
  const x = 5.9, w = W - M - x;
  rows(s, x, 1.5, w, [
    ['지도', '로봇이 방을 돌며 라이다로 벽을 그림 (SLAM)'],
    ['이동', 'Nav2가 지도 위에서 길을 찾고 장애물을 피해 목표로'],
    ['결과', '부품 앞 목표 12회 모두 도착. 실제 오차 4.5~5.2 cm, 4.4~7.3° (3회 측정)'],
  ], { labelW: 1.1, rowH: 0.8 });
  text(s, '찾아낸 문제와 대응', { x, y: 4.05, w, h: 0.35, fontSize: 17, bold: true, color: RED });
  rows(s, x, 4.5, w, [
    ['가짜 성공', '안 움직였는데 "도착" 보고 (위치 정보가 늦을 때). 도착 뒤 실제 위치로 다시 확인'],
    ['맴돌기', '목표 방향이 크게 꺾이면 목표 근처에서 계속 돎. 목표 방향을 오는 방향에 맞춤'],
  ], { labelW: 1.4, rowH: 0.95, fontSize: 14 });
}

// 8 A 상태머신 --------------------------------------------------------------
{
  const s = base(3, '작업 순서 관리: 문제가 생기면 멈추기', { note: '실제 Nav2, 정렬, 집기 대신 모의 상대(mock)로 시험' });
  const st = ['시작 확인', '이동', '도착 확인', '정렬', '집기', '완료'];
  const bw = 1.75, gap = 0.29, y = 1.6;
  st.forEach((t, i) => {
    const x = M + i * (bw + gap);
    s.addShape(pres.shapes.RECTANGLE, { x, y, w: bw, h: 0.75, fill: { color: 'FFFFFF' },
      line: { color: i === 5 ? BRAND : INK, width: i === 5 ? 2 : 1 } });
    text(s, t, { x, y, w: bw, h: 0.75, fontSize: 16, bold: true, align: 'center', valign: 'middle',
      color: i === 5 ? BRAND : INK });
    if (i < st.length - 1) arrow(s, x + bw + 0.03, y + 0.375, gap - 0.06);
    if (i < 5) arrow(s, x + bw / 2, y + 0.8, 0, 0.55, RED);
  });
  const fx = M, fw = 5 * (bw + gap) - gap;
  s.addShape(pres.shapes.RECTANGLE, { x: fx, y: 2.95, w: fw, h: 0.6, fill: { color: 'FFFFFF' }, line: { color: RED, width: 1.25 } });
  text(s, '실패 코드 남기고 차체 정지', { x: fx, y: 2.95, w: fw, h: 0.6, fontSize: 16, bold: true, color: RED,
    align: 'center', valign: 'middle' });
  text(s, '모의 시험 25가지 중 예', { x: M, y: 3.95, w: 6, h: 0.35, fontSize: 17, bold: true });
  const cx = [M, M + 2.3, M + 8.2], cw = [2.2, 5.8, W - 2 * M - 8.2];
  [['가짜 성공', 'Nav2는 성공이라는데 실제 위치가 목표에서 1 m', '이동 실패로 기록'],
    ['위치 정보 끊김', '이동 중 지도 기준 위치가 안 옴', '이동 실패로 기록'],
    ['응답 없음', '정렬 서버가 답을 안 함', '시간 초과 뒤 취소'],
    ['부품 놓침', '정렬 뒤 부품 위치가 안 옴', '집기 안 함']].forEach((row, r) => {
    const y = 4.4 + r * 0.52;
    hline(s, M, y, W - 2 * M);
    row.forEach((t, i) => text(s, t, { x: cx[i], y: y + 0.12, w: cw[i], h: 0.35, fontSize: 14,
      bold: i !== 1, color: i === 2 ? BRAND : INK }));
  });
  hline(s, M, 4.4 + 4 * 0.52, W - 2 * M);
}

// 9 C 인식 ------------------------------------------------------------------
{
  const s = base(3, '부품 찾기: 시뮬레이터 사진으로 YOLO 학습', {});
  img(s, 'team_parts.png', M, 1.45, W - 2 * M, 2.2, { center: true, alt: '부품 4종 모델' });
  const y = 3.9;
  rows(s, M, y, W - 2 * M, [
    ['사진 모으기', '부품 종류, 개수(1~6개), 위치, 카메라 각도(20~70°), 거리(0.25~1.2 m), 조명을 바꿔 가며 자동 촬영. 정답 박스도 자동'],
    ['검출 노드', '카메라 영상을 받아 부품 박스를 냄. 사진 찍은 시각을 그대로 넘겨 정렬에서 지연 계산에 씀'],
    ['결과', '팀 로봇 카메라에서 4종 모두 217장 중 217장 검출, 초당 10.8장', BRAND],
    ['개선', '빈 박스 거르기로 잘못 검출 254건 제거. pin을 황동색으로 바꿔 검출 끊김 해결'],
  ], { labelW: 1.7, rowH: 0.7, fontSize: 14 });
}

// 9-2 C 속도, 새 팔 자세 점검 ---------------------------------------------------
{
  const s = base(3, '부품 찾기: 속도와 통합 준비', { note: 'i5-1240P 노트북, 7차 모델 OpenVINO, 각 60초 이상 측정' });
  const cw = 5.6;
  s.addChart(pres.charts.BAR, [{ name: 'RTF', labels: ['best_effort', 'reliable', 'best_effort로 복귀'],
    values: [0.90, 0.53, 0.83] }], chartOpts({ x: M, y: 1.45, w: cw, h: 3.6,
    chartColors: [BRAND, RED, BRAND], title: '시뮬레이터 속도 (1.0 = 실제 시간)', valAxisMaxVal: 1.1,
    valAxisMinVal: 0, dataLabelFormatCode: '0.00' }));
  text(s, '사진 받는 방식을 reliable로 바꾸면 수신은 늘지만 처리 속도는 같고 시뮬레이터만 느려짐',
    { x: M, y: 5.15, w: cw, h: 0.7, fontSize: 14 });
  const x = M + cw + 0.5, w = W - M - x;
  rows(s, x, 1.5, w, [
    ['기본 모델', '7차 모델을 OpenVINO(f32)로 변환해 기본값으로'],
    ['추론 속도', '사진 1장 41 ms, 초당 약 24장 (스레드 4)', BRAND],
    ['새 팔 자세', 'MoveIt2 관측 자세에서 다시 확인. Near 3종 매 프레임, Pre-grasp pin 12/12', BRAND],
    ['장시간', '70분 켜 두면 추론은 그대로, 시뮬레이터만 점점 느려짐. 30분마다 재시작 권장'],
  ], { labelW: 1.4, rowH: 0.95, fontSize: 14 });
  hline(s, M, 6.05, W - 2 * M);
  text(s, [{ text: '남은 것  ', options: { bold: true, color: RED } },
    { text: 'Gazebo, MoveIt2, YOLO를 같이 켜면 초당 1.7~2.7장. 통합 실행에서 속도 확보' }],
  { x: M, y: 6.2, w: W - 2 * M, h: 0.4, fontSize: 15 });
}

// 10 B 팔 -------------------------------------------------------------------
{
  const s = base(3, '집기 준비: 팔, 카메라 자세, 깊이', {});
  const cw = 5.0;
  const r = img(s, 'vs_gazebo_after.png', M, 1.5, cw, 3.75, { alt: '팔 카메라 화면' });
  text(s, 'Near 자세 카메라 화면 (아래로 58°)', { x: M, y: r.y + r.h + 0.05, w: r.w, h: 0.3, fontSize: 12, color: GRAY });
  const x = M + cw + 0.4, w = W - M - x;
  rows(s, x, 1.5, w, [
    ['팔', 'DOFBOT을 차체 위에 통합. 관절 범위 제한'],
    ['동작 계획', 'MoveIt2와 ros2_control로 Gazebo 팔, 집게 제어. 충돌 검사 경로 계획'],
    ['카메라 자세', 'Far 아래로 22° 멀리서 찾기, Near 58° 정렬, Pre-grasp 69° 집기 직전. MoveIt2로 움직이는 자세 서버'],
    ['깊이', '렌더러를 바꿔 깊이 값이 안 나오던 문제 해결. 부품 윗면 거리 오차 1 mm 안', BRAND],
  ], { labelW: 1.5, rowH: 0.95, fontSize: 15 });
}

// 10-2 B 집기 ---------------------------------------------------------------
{
  const s = base(3, '집기: MoveIt2로 블록 집어 들기', { note: 'Gazebo, 차체 정지 상태, 블록 위치는 시뮬레이터에서 직접 받음 (12/22)' });
  const st = ['블록 위치 확인', '경로 계획, 충돌 검사', '집게 열고 접근', '수직 하강, 집기',
    '50 mm 들고 3초', '내려놓고 놓기', 'Home 복귀'];
  const bw = 1.5, gap = 0.22, y = 1.6;
  st.forEach((t, i) => {
    const x = M + i * (bw + gap);
    s.addShape(pres.shapes.RECTANGLE, { x, y, w: bw, h: 0.95, fill: { color: 'FFFFFF' },
      line: { color: i === 4 ? BRAND : INK, width: i === 4 ? 2 : 1 } });
    text(s, t, { x: x + 0.08, y, w: bw - 0.16, h: 0.95, fontSize: 14, bold: true, align: 'center', valign: 'middle',
      color: i === 4 ? BRAND : INK });
    if (i < st.length - 1) arrow(s, x + bw + 0.02, y + 0.475, gap - 0.04);
  });
  const cw = (W - 2 * M - 0.5) / 2;
  text(s, '결과', { x: M, y: 3.0, w: cw, h: 0.4, fontSize: 18, bold: true, color: BRAND });
  rows(s, M, 3.5, cw, [
    ['물체', 'block 25 × 25 × 40 mm, 30 g'],
    ['들기', '목표 50 mm, 실제 50.0 mm', BRAND],
    ['유지', '3초 동안 미끄러짐 없음', BRAND],
    ['마무리', '내려놓기, Home 복귀 성공'],
  ], { labelW: 1.2, rowH: 0.62, fontSize: 15 });
  const x = M + cw + 0.5;
  text(s, '바꾼 것', { x, y: 3.0, w: cw, h: 0.4, fontSize: 18, bold: true });
  rows(s, x, 3.5, cw, [
    ['집게', '평행 집기 패드와 충돌 모양 추가'],
    ['블록', '실험 때 자동으로 생기는 블록 모델'],
    ['약속', '집게 제어, 관측 자세 형식을 공통 문서에 반영'],
  ], { labelW: 1.2, rowH: 0.62, fontSize: 15 });
  hline(s, M, 6.15, W - 2 * M);
  text(s, [{ text: '남은 것  ', options: { bold: true, color: RED } },
    { text: '반복 시험으로 성공률 재기, YOLO 위치로 집기, 집기 명령 서버(Grasp), 상태머신 연결' }],
  { x: M, y: 6.3, w: W - 2 * M, h: 0.4, fontSize: 15 });
}

// 11 D 정렬 (한 장) ----------------------------------------------------------
{
  const s = base(3, '정렬: 집기 전에 차체 위치 미세 조정', { note: 'Gazebo, Near 자세 카메라, 부품까지 목표 거리 40 cm' });
  const cw = 3.9;
  [['정렬 전', 'vs_gazebo_before.png', RED, '거리 오차 약 12 cm', [340, 38]],
    ['정렬 후', 'vs_gazebo_after.png', BRAND, '거리 오차 8 mm, 약 5초', [322, 224]]]
    .forEach(([t, f, c, cap, p], i) => {
      const x = M + i * (cw + 0.3);
      text(s, t, { x, y: 1.4, w: cw, h: 0.4, fontSize: 17, bold: true, color: c });
      const r = img(s, f, x, 1.85, cw, 2.95, { center: true, alt: t });
      const cx = r.x + (p[0] / 640) * r.w, cy = r.y + (p[1] / 480) * r.h;
      ring(s, cx, cy + 0.03, 0.26, 0.26, c);
      text(s, cap, { x, y: r.y + r.h + 0.08, w: cw, h: 0.35, fontSize: 14, align: 'center' });
    });
  const x = M + 2 * cw + 0.75, w = W - M - x;
  rows(s, x, 1.5, w, [
    ['정차 오차', '최대 10 cm, 14° 어긋나도 20/20, 최대 9.6 mm', BRAND],
    ['같은 부품', '12 cm 옆 같은 pin: 예상 위치로 옆 pin 정렬 3회에서 0회', BRAND],
    ['느린 검출', '1초에 1번, 0.8초 늦어도 이동 보정으로 15회 중 12회'],
  ], { labelW: 1.25, rowH: 1.1, fontSize: 14 });
  hline(s, M, 5.75, W - 2 * M);
  text(s, [{ text: '왜  ', options: { bold: true } },
    { text: 'Nav2는 약 5 cm, 7° 어긋나게 멈추는데 팔은 2 cm, 3° 안이 필요.  ' },
    { text: '어떻게  ', options: { bold: true } },
    { text: '카메라로 거리, 방향 오차를 재서 앞뒤, 회전으로 줄이고 멈춘 뒤 사진 3장으로 확인' }],
  { x: M, y: 5.9, w: W - 2 * M, h: 0.9, fontSize: 15 });
}

// 13 통합 현황 --------------------------------------------------------------
{
  const s = base(4, '통합: 사전 점검 끝, 브랜치 합치는 중', {});
  const cw = (W - 2 * M - 0.5) / 2;
  text(s, '확인됨', { x: M, y: 1.45, w: cw, h: 0.4, fontSize: 18, bold: true, color: BRAND });
  rows(s, M, 1.95, cw, [
    ['속도', '팔 단 로봇도 시뮬레이터가 실제 시간 속도로 돎'],
    ['라이다', '자기 팔을 장애물로 잘못 보지 않음'],
    ['깊이', '안 나오던 깊이 값, 렌더러 바꿔 해결'],
    ['거리', '부품에서 35 cm에 서면 차체, 팔이 부품에 안 닿음 (여유 7 cm 이상)'],
    ['합치기', '팀 브랜치를 한곳에 합치는 중. 경로 위 시험 큐브 빼기, 겹친 자세 서버 정리'],
  ], { labelW: 1.0, rowH: 0.8, fontSize: 14 });
  const x = M + cw + 0.5;
  text(s, '합의됨', { x, y: 1.45, w: cw, h: 0.4, fontSize: 18, bold: true, color: BRAND });
  rows(s, x, 1.95, cw, [
    ['명령 형식', '정렬(Align), 집기(Grasp) 요청과 결과 형식 확정, 공통 브랜치 반영'],
    ['넘김 조건', '정렬 오차 2 cm, 3° 안 + 멈춘 뒤 사진 3장이면 집기로'],
    ['실패 코드', '8가지. 팔이 못 닿으면 거리 바꿔 다시 정렬, 최대 2회'],
    ['같은 부품', '예상 위치 반경 8 cm, 후보가 3 cm 안으로 비슷하면 멈추고 다시 시도'],
  ], { labelW: 1.3, rowH: 0.8, fontSize: 14 });
  hline(s, M, 6.05, W - 2 * M);
  text(s, [{ text: '아직  ', options: { bold: true, color: RED } },
    { text: '네 기능을 실제로 이어서 돌린 시험 없음. 작업 순서 관리는 모의 상대로만 시험' }],
  { x: M, y: 6.2, w: W - 2 * M, h: 0.5, fontSize: 16 });
}

// 14 다음 할 일 -------------------------------------------------------------
{
  const s = base(5, '다음 할 일');
  rows(s, M, 1.5, W - 2 * M, [
    ['팀 전체', '통합 1단계: 이동, 정렬, 집기를 실제 노드로 이어서 한 번에', BRAND],
    ['이동', '작업 순서 관리를 실제 Nav2, 정렬 서버와 연결해 시험'],
    ['집기', '반복 집기로 성공률 재기, YOLO 위치로 집기, 집기 명령 서버(Grasp)'],
    ['인식', '통합 실행(Gazebo, MoveIt2, YOLO 동시)에서 검출 속도 확보'],
    ['정렬', '집기와 이어 붙여 정렬 오차별 집기 성공률 재기'],
  ], { labelW: 1.8, rowH: 0.72 });
  hline(s, M, 5.6, W - 2 * M);
  text(s, '정리: 각 기능은 시뮬레이션에서 동작. 남은 핵심은 하나로 잇기', { x: M, y: 5.8, w: W - 2 * M, h: 0.5,
    fontSize: 19, bold: true, color: BRAND });
}

// 부록 ----------------------------------------------------------------------
// 부록: 정렬 결과 상세
{
  const s = base(5, '정렬 결과 상세', { appendix: true, note: '회색: 바꾸기 전, 파랑: 바꾼 뒤, 빨강: 잘못된 결과. 3은 모의 입력, 나머지는 Gazebo' });
  const cw = (W - 2 * M) / 3;
  circleNum(s, 1, M + 0.17, 1.62, BRAND);
  text(s, '정차 오차 (20회)', { x: M + 0.45, y: 1.45, w: cw - 0.5, h: 0.35, fontSize: 17, bold: true });
  text(s, '20/20', { x: M, y: 2.3, w: cw - 0.4, h: 0.8, fontSize: 46, bold: true, color: BRAND });
  text(s, '성공 (출발 오차 최대 10 cm, 14°)', { x: M, y: 3.15, w: cw - 0.4, h: 0.35, fontSize: 15 });
  text(s, '9.6 mm', { x: M, y: 3.8, w: cw - 0.4, h: 0.6, fontSize: 31, bold: true, color: BRAND });
  text(s, '최대 거리 오차 (허용 20 mm)', { x: M, y: 4.45, w: cw - 0.4, h: 0.35, fontSize: 15 });
  text(s, '평균 4.9초', { x: M, y: 4.95, w: cw - 0.4, h: 0.35, fontSize: 15, color: GRAY });
  const x2 = M + cw + 0.2;
  vline(s, M + cw, 1.45, 4.9);
  circleNum(s, 2, x2 + 0.17, 1.62, BRAND);
  text(s, '같은 부품 12 cm 옆 (20회)', { x: x2 + 0.45, y: 1.45, w: cw - 0.6, h: 0.35, fontSize: 17, bold: true });
  s.addChart(pres.charts.BAR, [{ name: '옆 pin 정렬', labels: ['바꾸기 전', '예상 위치 사용'], values: [3, 0] }],
    chartOpts({ x: x2, y: 1.95, w: cw - 0.4, h: 3.3, chartColors: [RED, BRAND], title: '옆 pin에 정렬 (회)',
      valAxisMaxVal: 4, valAxisMinVal: 0 }));
  text(s, '부품 예상 위치로 후보를 좁힘. 헷갈리면 멈춤', { x: x2, y: 5.4, w: cw - 0.4, h: 0.7, fontSize: 14 });
  const x3 = M + 2 * cw + 0.2;
  vline(s, M + 2 * cw, 1.45, 4.9);
  circleNum(s, 3, x3 + 0.17, 1.62, BRAND);
  text(s, '느린 검출 (15회)', { x: x3 + 0.45, y: 1.45, w: cw - 0.6, h: 0.35, fontSize: 17, bold: true });
  s.addChart(pres.charts.BAR, [{ name: '성공', labels: ['바꾸기 전', '첫 사진 대기', '+ 이동 보정'],
    values: [1, 8, 12] }], chartOpts({ x: x3, y: 1.95, w: cw - 0.4, h: 3.3,
    chartColors: ['A6A6A6', BRAND, BRAND], title: '성공 (회)', valAxisMaxVal: 15, valAxisMinVal: 0 }));
  text(s, '검출 1초에 1번, 0.8초 늦게 와도 사진 찍은 뒤 움직인 만큼 보정', { x: x3, y: 5.4, w: cw - 0.4, h: 0.7, fontSize: 14 });
  text(s, '세 시험 모두 거짓 성공(성공이라 했는데 실제는 범위 밖) 0회', { x: M, y: 6.4, w: W - 2 * M, h: 0.35, fontSize: 15, bold: true });
}
{
  const s = base(5, '정렬 계산식과 설정값', { appendix: true });
  rows(s, M, 1.5, W - 2 * M, [
    ['오차', '거리 오차 = √(x² + y²) − 목표 거리,  방향 오차 = atan2(y, x)   (x, y: 차체 기준 부품 위치)'],
    ['속도', '앞뒤 속도 = 1.0 × 거리 오차,  회전 속도 = 1.0 × 방향 오차 (최대값 제한, 방향이 크면 회전 먼저)'],
    ['허용', '거리 2 cm, 방향 0.05 rad. 정지는 그 절반 안, 완료는 정지 후 사진 3장'],
    ['놓침', '이동 중 1초, 서 있을 때(첫 사진 전, 정지 후) 3초 새 사진 없으면 실패'],
    ['예상 위치', '반경 0.08 m (팀 확정), 구분 불가 0.03 m (잠정)'],
    ['이동 보정', '바퀴 기록(odom)으로 사진 찍은 순간부터 지금까지 움직인 만큼 부품 위치를 옮겨 계산'],
  ], { labelW: 1.6, rowH: 0.75 });
}
{
  const s = base(5, '사진 출처', { appendix: true });
  rows(s, M, 1.5, W - 2 * M, [
    ['과제', 'Ocado warehouse bots, Techwords, CC BY-SA 4.0, Wikimedia Commons'],
    ['YOLO', 'Detected with YOLO (Schreibtisch mit Objekten), MTheiler, CC BY-SA 4.0, Wikimedia Commons'],
    ['깊이 카메라', 'Intel RealSense depth camera D435, Marc Auledas, CC BY-SA 4.0, Wikimedia Commons'],
    ['그 외', '로봇, 부품, 지도, 카메라 화면은 팀 모델과 지도로 직접 렌더링'],
  ], { labelW: 1.8, rowH: 0.65 });
}

(async () => {
  await pres.writeFile({ fileName: OUT });
  const zip = await JSZip.loadAsync(fs.readFileSync(OUT));
  for (const name of Object.keys(zip.files)) {
    if (zip.files[name].dir) { delete zip.files[name]; continue; }
    if (!/^ppt\/slides\/slide\d+\.xml$/.test(name)) continue;
    let x = await zip.file(name).async('string');
    x = x.replace(/<a:pPr(?![^>]*eaLnBrk)/g, '<a:pPr eaLnBrk="0"');
    x = x.replace(/<a:p>(?!<a:pPr)/g, '<a:p><a:pPr eaLnBrk="0"/>');
    x = x.replace(/lang="en-US"/g, 'lang="ko-KR"');
    zip.file(name, x);
  }
  fs.writeFileSync(OUT, await zip.generateAsync({ type: 'nodebuffer', compression: 'DEFLATE' }));
  console.log('wrote', OUT, page, 'slides');
})();
