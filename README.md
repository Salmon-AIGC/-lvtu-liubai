# 旅途留白 · 高鐵旅程模擬盤

網址：https://salmon-aigc.github.io/-lvtu-liubai/

這是「旅途留白」模擬盤的網站版。Claude 成品（artifact）的沙盒擋掉了四項功能，放到 GitHub Pages 這種一般 HTTPS 網站後就能使用：

| 功能 | 在這個網站上 |
| --- | --- |
| 沿線天氣 | 瀏覽器直接向 Open-Meteo 取資料 |
| 乘坐品質感測 | 走 HTTPS，按「啟用感測器」後讀取 devicemotion；iPhone 會先跳出動作感測授權 |
| 離線快取 | 自己的 service worker（`tools/sw.template.js`），按「離線準備」下載核心與全線照片 |
| 當日班表更新 | 先由瀏覽器向台灣高鐵官網逐站查詢（v2.1.1）；不行時由瀏覽器免金鑰讀 TDX 當日到發（v2.1.2）；再不行改讀 GitHub Actions 每天產生的 `api/timetable/<日期>.json` |

本程式非台灣高鐵官方產品，列車位置均為依時刻表推估。

## 乘坐品質（v2.1.4 起）

取最近 10 秒的三軸加速度（1.5–8 Hz）。大字是換算的芮氏地震規模，小字是原本的 aRMS（m/s²），震度用中央氣象署的分級。

- **芮氏規模**：依中央氣象署[地震百問](https://scweb.cwa.gov.tw/zh-tw/guidance/faqdetail/27)的定義計算：標準扭力式地震儀（週期 0.8 秒、倍率 2800、阻尼 0.8）的最大振幅取對數，再加距離修正量。修正量採用臺灣淺層地震的公式 0.00716R＋log R＋0.39（Shin, 1993，[引自此文](https://web.ntnu.edu.tw/~kjchen/published%20papers/2003%20Temporal%20.pdf)；R 為震源距離，振幅以毫米計）。v2.1.7 起，因為震動的就是量測裝置本身，震央距離和震源深度都是 0：log 0 沒有定義，而沒有傳播距離就沒有衰減和擴散，所以前兩項不計，只加 0.39。同樣的晃動，數字比 v2.1.6（深度 10 公里）小約 1.07，比 v2.1.5 以前（震央距離 100 公里）小約 2.61。這是換算值，不表示發生了地震。
- **震度**：級別與名稱用[交通部中央氣象署地震震度分級表](https://www.cwa.gov.tw/Data/service/hottopic/20230817_SC_NewInt.pdf)（109 年 1 月 1 日公告修正）。下面的說明句（20 字以內）是本程式依各級程度改寫的車上感受，不是官方原文。判定照[公告的計算流程](https://www.cwa.gov.tw/Data/service/Newsbb/CH/1081218earthquakepress.pdf)：4 級以下看最大加速度，5 級以上看最大速度。
- **震度下方的橫條**：在這一級之內的位置（對數刻度）。左端是這一級的下限，右端是下一級的門檻，50% 是剛好等於這個震度。

## 當日班表

v2.1.1 起，app 會先在使用者自己的瀏覽器裡向台灣高鐵官網「時刻表與票價查詢」逐站查詢當天的到發（十二站兩兩配對 66 組來回，三組同時進行），拼回每一班的停靠時刻，和 v1.x 的做法相同。成功的當日班表存在裝置上六小時。能不能讀到結果由官網決定（瀏覽器的跨網站讀取規則）：官網不允許時，第一個查詢就會失敗，不會再送其他查詢，半小時後才會再試，這時改用下面由 GitHub Actions 整理的檔案。結果顯示在「設定與本地資料 → 當日班表（由這台裝置查詢）」，那裡也有「立即查詢今天」按鈕。

v2.1.2：實測 iPad Safari 讀不到官網的回應（官網不允許其他網站讀取），所以官網失敗後，app 改由使用者的瀏覽器直接向交通部運輸資料流通服務平臺（TDX）讀當天的高鐵每日到發（`/api/basic/v2/Rail/THSR/DailyTimetable/TrainDate/<日期>`）。一次請求就是一整天，不需要金鑰，也不會把任何金鑰放進網頁。TDX 對沒有金鑰的請求有每個 IP 每天的次數上限，所以同一天的班表在裝置上存六小時，失敗後半小時才再試。GitHub Actions 從 GitHub 的機器免金鑰讀 TDX 會得到 HTTP 401，所以 Actions 這一層仍需要你在 repository secrets 加 `TDX_CLIENT_ID`、`TDX_CLIENT_SECRET`（也可以放在 `github-pages` environment 的 secrets）。

GitHub Actions（`.github/workflows/pages.yml`）在每天台北時間 03:20 與 15:20，以及每次推送時重新部署：

1. 把 `data.js` 內建、已核對過的完整營運日各寫成一個 `api/timetable/<日期>.json`。
2. 今天和明天的班表可以向台灣高鐵官網的時刻表查詢逐站取得（`tools/thsrc-boards.mjs`）：十二站兩兩配對共 66 組來回查詢，每組間隔約一秒，由各站發車與到站時刻拼回每一班車的完整停站，和 v1.x 的做法相同。2026 年 12 月實測時，官網的 CDN 拒絕來自 GitHub 伺服器的查詢（HTTP 405），所以這一步預設關閉；要開啟，在 **Settings → Secrets and variables → Actions → Variables** 新增變數 `THSRC_OFFICIAL`，值為 `1`。
3. 官網沒開啟或那一天拼不完整時，改向交通部運輸資料流通服務平臺（TDX）取該日的高鐵每日時刻表。兩者都用 app 自己的轉換與檢查函式產生同格式的檔案。

兩個來源都失敗時那一天就不產生檔案，app 會自動改用內建時刻表。TDX 沒帶金鑰時只能少量匿名呼叫，要穩定取得，請自己到 TDX 申請會員金鑰，再到這個儲存庫的 **Settings → Secrets and variables → Actions → New repository secret** 新增兩個 secret：

- `TDX_CLIENT_ID`
- `TDX_CLIENT_SECRET`

新增後到 **Actions → Deploy to GitHub Pages → Run workflow** 手動跑一次即可。金鑰只存在 GitHub secrets 裡，不會寫進網站檔案。

資料來源：交通部運輸資料流通服務平臺（TDX）、台灣高鐵。

## 離線快取的設計

- 照片放在不分版本的 `thsr-photos` 快取，部署新版不會清掉；只汰換目錄裡已移除或內容變了的照片。
- service worker 只接管 app 核心檔與沿線照片。下載連結、`api/`、`health.txt` 和其他網站一律直接走網路。
- 每個核心檔都以內容雜湊為參數下載，並比對 SHA-256 後才存入新版快取，避免 CDN 的舊檔被存在新版號底下。

## 本機建置

```
node tools/fetch-timetable.mjs   # 可省略
node tools/build.mjs             # 產生 _site/
```

照片出處與授權見 app 內「資料來源」及 `assets/scenery.json`。
