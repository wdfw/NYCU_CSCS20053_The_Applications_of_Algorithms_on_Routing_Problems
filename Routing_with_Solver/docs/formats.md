MCell專案要實作基於MAX-SAT的Detailed Router, \
專案參考論文[MCell paper](MCell.pdf)中的章節3.2.1, 3.2.2.1, 3.2.2.2 \
演算法流程如下:
1. router.readCircuitSpec要根據Input Format的格式讀取輸入檔案, 並建立一個對應大小的三維陣列來保存每一點所佔據的net 與 另一個對應大小的三維陣列來保存對應邊所佔據的net
2. 接著進入執行迴圈, 進行多次迭代調整
3. 每次迭代, router.generateGraph都會去初始化graph, 分配空間並將佔據的nets清除
4. 再透過router.generateClauses生成MAX-SAT所需的hard/soft constraints為檔案"clause.sat" (Solver輸入格式如Solver Input Format)
5. 再由router.getSysCommand得到由外部執行solver open-wbo所需的指令, 該指令要能讀取"clause.sat"並進行求解, 並將結果生成至"sat_result.txt" (Solver輸出格式如Solver Output Format)
6. 最後router.readSolverResult要去讀取求解結果"sat_result.txt", 並將對應 邊/點 設置成對應net, 再檢查是否滿足條件(Accept Condition)後回傳flag, 若接受則跳出, 反之重新執行迴圈, 並調整某些參數重新求解(目前先不要調整)
7. 最後將結果根據Output Format的格式進行輸出
## Input Format

```text
max_layer #
boundary # # # #
min_pitch_size #
via_cost #
nets #

<netname source_x source_y source_layer target_x target_y target_layer>
...
```

## Output Format

```text
x_coors #
# # ... #

y_coors #
# # ... #

<netname1> #
<x y layer>
<x y layer>
...
<x y layer>

<netname2> #
<x y layer>
<x y layer>
...
```

## Solver Input Format
WCNF 格式用來描述含有硬限制（Hard Clauses）與軟限制（Soft Clauses）的 MaxSAT 問題：
硬限制：必須被滿足的子句。
軟限制：可以不被滿足，但如果不滿足，就必須付出對應的權重（代價）。求解器的目標是讓未滿足軟限制的權重總和最小化。\
例如:
```text
c 這是一行註解，求解器會自動忽略
p wcnf 4 5 10
10 1 2 0
10 -2 3 0
4 -1 0
3 -3 4 0
5 -4 0
```
解釋:\
  以小寫字母 c 開頭的行皆為註解。可以放在檔案的任何地方，通常放在最頂端。\
語法：p wcnf <variables\> <clauses\> <top\>

描述行 p wcnf 4 5 10 \
4：代表這個問題中總共使用了 4 個變數（編號為 1, 2, 3, 4）。\
5：代表總共有 5 個子句（包含硬限制與軟限制）。\
10：代表頂權重 (Top Weight)。這是一個非常重要的數值，用來區分硬限制與軟限制。任何子句的權重只要大於或等於這個 Top 值，就會被求解器視為硬限制。

其餘行(子句行)\
每一行代表一個子句，第一項永遠是該子句的權重，中間是變數（正數代表正字面量，負數代表反字面量），最後永遠以 0 作為該行的結尾。\
對照上面的範例：\
10 1 2 0：權重為 10（等於 Top），所以是硬限制，表示 x_1 or x_2 必須成立。\
10 -2 3 0：權重為 10（等於 Top），硬限制。表示 (~x_2) or x_3 必須成立。\
4 -1 0：權重為 4（小於 Top），所以是軟限制。如果不滿足 ~x_1，代價（Penalty）就是4。\
3 -3 4 0：權重為 3，軟限制。不滿足 (~x_3) or x_4的代價是 3。\
5 -4 0：權重為 5，軟限制。不滿足 ~x_4 的代價是 5。

## Solver Output Format
```text
c [這裡會有一堆求解器的運行統計資訊，例如時間、記憶體、衝突次數等]
s [Status]
v -1 2 3 -4
```
狀態行 (Status Line) — s 開頭 \
s OPTIMUM FOUND: 找到了最佳解\
s SATISFIABLE: 找到了可行解，但「不保證」是最佳解 \
s UNSATISFIABLE: 無解，代表你的硬限制（Hard Clauses）彼此衝突\
賦值行 (Value Line) — v 開頭\
v <literal_1\> <literal_2\> ... <literal_n\>
數字代表變數編號（對應你輸入檔 input.wcnf 裡的變數）。\
正數（例如 2）：代表該變數必須設定為 True (1)。\
負數（例如 -1）：代表該變數必須設定為 False (0)。\
如果輸出為 v -1 2 3 -4，代表最終的答案矩陣為：
x_1=False, x_2=True, x_3=True, x_4=False

## Accept Condition
1. 每一個pin腳都沒有空接
2. 邊/點 之間只能被0/1條net佔據
3. pin與pin之間要連接起來, 不可以有斷點