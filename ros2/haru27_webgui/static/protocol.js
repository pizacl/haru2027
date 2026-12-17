// Operator PC and simulation share only four-byte little-endian packets.
// Status occupies a normal pose slot. There are no initial snapshots.
export function decode(buffer) {
  if (buffer.byteLength !== 4) return null;
  const bits = new DataView(buffer).getUint32(0, true);
  const mode = bits & 7;
  if (mode === 7) {
    return {stage: (bits >> 3) & 31, camp: (bits >> 8) & 7, fronts: (bits >> 11) & 7,
      lane: (bits >> 14) & 3, time: (bits >>> 16) / 100};
  }
  if (mode === 3 || mode === 6) return null;
  return {mode, pose: [(((bits >> 3) & 2047) - 1024) * .004,
    (((bits >> 14) & 2047) - 1024) * .004, (bits >> 25) * Math.PI / 64]};
}

export function command(input, sequence) {
  const packet = new Uint8Array(4);
  packet[0] = ((sequence & 31) << 3) | (input.mode & 3);
  if (input.mode === 1 && input.enabled) {
    packet[0] |= 4;
    [input.x, input.y, input.w].forEach((v, i) => {
      packet[i + 1] = Math.round(Math.max(-1, Math.min(1, v)) * 127);
    });
  }
  return packet;
}

// Indices correspond to the action and condition names in live_match.cpp.
export const stages = [
  ['initial', '開始待ち'], ['manual', '手動走行'], ['recover', '中断位置へ復帰'],
  ['start', '最初の補給球へ移動'], ['pickup', '補給球を把持'],
  ['cross_row', 'キャンプへ搬送'], ['drop', 'キャンプへ投下'],
  ['return_row', '次の補給球へ移動'], ['approach', 'フロントへ接近'],
  ['HasLiftCredit', '持ち上げ可能数を確認'], ['TrenchAvailable', 'トレンチの空きを確認'],
  ['HoldingOwnSupply', '補給球の保持を確認'], ['GraspFront', 'フロントを把持'],
  ['LiftFront', 'フロントを持ち上げ'], ['CarryToOpponentHead', '相手ヘッドへ搬送'],
  ['FrontFullyInsideOpponentHead', 'ヘッド内への進入を確認'],
  ['ChassisStopped', '機体の停止を確認'], ['DropSupplyByGravity', '補給球を投下'],
  ['SupplyStored', '収納を確認'], ['LowerFront', 'フロントを降下'],
  ['FrontGrounded', '接地を確認'], ['ReleaseFront', 'フロントを開放'],
  ['RetreatFromHead', 'ヘッドから退出'],
  ['wait_opponent', '相手の退出を待機'], ['withdraw', '進入を中止して退避'],
  ['reroute', '空きレーンへ移動'], ['possession', 'ポゼッション成立'],
];
