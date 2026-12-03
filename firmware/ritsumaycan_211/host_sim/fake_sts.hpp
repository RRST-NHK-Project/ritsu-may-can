#pragma once
void fakeStsPower(int servo, bool on);
void fakeStsBlock(int servo, bool blocked);  // 何かに当たって動けない
void fakeStsPush(int servo, int steps);      // 力が抜けている時に、手で動かす
void fakeStsStatus(int servo, int bits);     // サーボ自身の故障
void fakeStsSingleTurn(int servo, bool on);  // 角度の下限・上限を 0〜4095 に戻す（設定の間違い）
void fakeStsEcho(bool on);                   // 送った物が自分にも聞こえる線
void fakeStsDropSync(int count);             // まとめて書く命令を count 回だけ取りこぼす
void fakeStsTurns();                         // 動いた量の実際の値を stderr に出す
