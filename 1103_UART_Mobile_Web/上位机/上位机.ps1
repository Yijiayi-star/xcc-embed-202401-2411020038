# 实验四 上位机（免安装版，只需 Windows 自带 PowerShell）
# 功能：读串口文本行 -> 缓存最新有效样本 -> 提供网页给电脑和手机 -> 接收校时请求
# 协议：ENV,<seq>,<temp>,<humi>,OK | ERR,DHT11,<seq> | ACK,<n> | TIME,OK | INVALID
#
# 用法：.\上位机.ps1 -Port COM9 -Web 8765
#      关闭本窗口即停止服务

param(
    [string]$Port = "COM9",
    [int]$Web = 8765,
    [switch]$NoAutoSync
)

$ErrorActionPreference = "Continue"

$state = @{
    connected = $false
    sensor    = "WAIT"
    seq       = 0
    temp      = $null
    humi      = $null
    hasSample = $false
    last      = [datetime]::MinValue
    env       = 0
    err       = 0
    ack       = 0
    sync      = "--"
    trendT    = New-Object System.Collections.ArrayList
    trendH    = New-Object System.Collections.ArrayList
}

function Add-Sample([double]$t, [double]$h) {
    $state.temp = $t
    $state.humi = $h
    $state.hasSample = $true
    $null = $state.trendT.Add($t)
    $null = $state.trendH.Add($h)
    while ($state.trendT.Count -gt 180) { $state.trendT.RemoveAt(0) }
    while ($state.trendH.Count -gt 180) { $state.trendH.RemoveAt(0) }
}

function Handle-Line([string]$line) {
    $state.last = Get-Date
    if ($line.StartsWith("ENV,")) {
        $f = $line.Split(',')
        if ($f.Length -ge 4) {
            $seq = 0; $t = 0.0; $h = 0.0
            if ([int]::TryParse($f[1], [ref]$seq) -and
                [double]::TryParse($f[2], [Globalization.NumberStyles]::Float, [Globalization.CultureInfo]::InvariantCulture, [ref]$t) -and
                [double]::TryParse($f[3], [Globalization.NumberStyles]::Float, [Globalization.CultureInfo]::InvariantCulture, [ref]$h)) {
                $state.seq = $seq
                $state.sensor = "OK"
                $state.env++
                Add-Sample $t $h
            }
        }
    }
    elseif ($line.StartsWith("ERR,")) {
        $state.sensor = "ERR"
        $state.err++
    }
    elseif ($line.StartsWith("ACK,")) {
        $n = 0
        if ([int]::TryParse($line.Substring(4), [ref]$n)) { $state.ack = $n }
    }
    elseif ($line -eq "TIME,OK") { $state.sync = "OK" }
    elseif ($line -eq "INVALID")  { $state.sync = "INV" }
}

function Get-DataJson {
    if ($state.last -eq [datetime]::MinValue) { $age = 9999 } else { $age = [math]::Round(((Get-Date) - $state.last).TotalSeconds, 1) }
    $stale = ($age -gt 7)
    $tempTxt = if ($state.hasSample) { $state.temp.ToString("0.0", [Globalization.CultureInfo]::InvariantCulture) } else { "null" }
    $humiTxt = if ($state.hasSample) { $state.humi.ToString("0.0", [Globalization.CultureInfo]::InvariantCulture) } else { "null" }
    $recv = if ($state.last -eq [datetime]::MinValue) { "--" } else { $state.last.ToString("HH:mm:ss") }
    $conn = if ($state.connected) { "true" } else { "false" }
    $st = if ($stale) { "true" } else { "false" }
    $tt = ($state.trendT | ForEach-Object { $_.ToString("0.0", [Globalization.CultureInfo]::InvariantCulture) }) -join ","
    $th = ($state.trendH | ForEach-Object { $_.ToString("0.0", [Globalization.CultureInfo]::InvariantCulture) }) -join ","
    return '{"connected":' + $conn + ',"sensor_status":"' + $state.sensor + '","stale":' + $st +
           ',"seq":' + $state.seq + ',"temp":' + $tempTxt + ',"humi":' + $humiTxt +
           ',"age":' + $age + ',"recv_time":"' + $recv + '","env_count":' + $state.env +
           ',"err_count":' + $state.err + ',"ack_count":' + $state.ack + ',"sync":"' + $state.sync +
           '","trend_temp":[' + $tt + '],"trend_humi":[' + $th + ']}'
}

$page = @'
<!DOCTYPE html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ENV Monitor</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#060a14;color:#e8f4ff;font-family:-apple-system,'Segoe UI','Microsoft YaHei',sans-serif;
 min-height:100vh;display:flex;align-items:center;justify-content:center;padding:16px}
.card{width:100%;max-width:520px;background:linear-gradient(160deg,#0d1a2b,#0a1526);
 border:1px solid #17324d;border-radius:18px;padding:18px 18px 14px;box-shadow:0 0 24px rgba(0,180,255,.14)}
.title{font-size:13px;letter-spacing:2px;color:#5fd0ff;text-align:center;margin-bottom:14px}
.big{display:flex;justify-content:space-between;gap:10px}
.item{flex:1;text-align:center}
.lab{font-size:12px;color:#7fa6c8;letter-spacing:1px}
.val{font-size:46px;font-weight:700;line-height:1.1;color:#fff;text-shadow:0 0 18px rgba(0,200,255,.45)}
.unit{font-size:13px;color:#7fa6c8}
canvas{width:100%;height:90px;display:block;margin-top:8px}
.row{display:flex;justify-content:space-between;font-size:12px;color:#8fb3d1;margin-top:8px;
 border-top:1px dashed #17324d;padding-top:8px}
.dot{display:inline-block;width:7px;height:7px;border-radius:50%;margin-right:5px;vertical-align:middle;background:#5c7d99}
.ok{background:#00e08a;box-shadow:0 0 8px #00e08a}
.bad{background:#ff4d5e;box-shadow:0 0 8px #ff4d5e}
.warn{background:#ffc53d;box-shadow:0 0 8px #ffc53d}
button{width:100%;margin-top:12px;padding:12px;border:none;border-radius:12px;font-size:15px;
 color:#031018;background:linear-gradient(90deg,#37e0ff,#00a2ff);font-weight:600}
button:active{opacity:.7}
.tip{font-size:11px;color:#5c7d99;text-align:center;margin-top:10px;line-height:1.6}
</style></head><body>
<div class="card">
  <div class="title">USART CLOCK + DHT11 MONITOR</div>
  <div class="big">
    <div class="item"><div class="lab">TEMP</div><div class="val" id="t">--.-</div><div class="unit">°C</div></div>
    <div class="item"><div class="lab">HUMI</div><div class="val" id="h">--.-</div><div class="unit">%RH</div></div>
  </div>
  <canvas id="cv" width="600" height="180"></canvas>
  <div class="row"><span><span class="dot" id="d1"></span><span id="st">连接中</span></span><span id="age">--</span></div>
  <div class="row"><span>SEQ <b id="seq">0</b></span><span>ENV <b id="env">0</b></span>
    <span>ERR <b id="err">0</b></span><span>ACK <b id="ack">0</b></span></div>
  <div class="row"><span>更新时间 <b id="rt">--</b></span><span>校时 <b id="sy">--</b></span></div>
  <button id="btn">一键校时</button>
  <div class="tip">手机需与电脑同一网络，访问 http://电脑IP:8765/</div>
</div>
<script>
var td=[],hd=[];
function draw(){
  var c=document.getElementById('cv'),g=c.getContext('2d');
  g.clearRect(0,0,c.width,c.height);
  if(td.length<2)return;
  var all=td.concat(hd),lo=Math.min.apply(null,all)-3,hi=Math.max.apply(null,all)+3;
  function line(arr,col){
    g.beginPath();g.strokeStyle=col;g.lineWidth=2;
    for(var i=0;i<arr.length;i++){
      var x=i*(c.width/Math.max(arr.length-1,1));
      var y=c.height-4-(arr[i]-lo)/((hi-lo)||1)*(c.height-10);
      i?g.lineTo(x,y):g.moveTo(x,y);
    }
    g.stroke();
  }
  line(hd,'#37e0ff');line(td,'#ffb03a');
}
function tick(){
  fetch('/api/data').then(function(r){return r.json()}).then(function(d){
    document.getElementById('t').textContent=d.temp===null?'--.-':d.temp.toFixed(1);
    document.getElementById('h').textContent=d.humi===null?'--.-':d.humi.toFixed(1);
    document.getElementById('seq').textContent=d.seq;
    document.getElementById('env').textContent=d.env_count;
    document.getElementById('err').textContent=d.err_count;
    document.getElementById('ack').textContent=d.ack_count;
    document.getElementById('rt').textContent=d.recv_time;
    document.getElementById('sy').textContent=d.sync;
    var dot=document.getElementById('d1'),st=document.getElementById('st');
    if(!d.connected){dot.className='dot bad';st.textContent='串口未连接';}
    else if(d.stale){dot.className='dot warn';st.textContent='数据过期';}
    else{dot.className='dot ok';st.textContent='已连接 · '+d.sensor_status;}
    document.getElementById('age').textContent=d.age>999?'--':d.age.toFixed(0)+' 秒前';
    td=d.trend_temp;hd=d.trend_humi;draw();
  }).catch(function(){
    document.getElementById('d1').className='dot bad';
    document.getElementById('st').textContent='服务未响应';
  });
}
document.getElementById('btn').onclick=function(){
  fetch('/api/sync',{method:'POST'}).then(function(r){return r.json()}).then(function(d){
    alert(d.ok?'已发送校时：'+d.sent:'发送失败：'+d.msg);
  });
};
tick();setInterval(tick,1000);
</script></body></html>
'@

function Send-Response($stream, [string]$status, [string]$type, [string]$body) {
    $bytes = [Text.Encoding]::UTF8.GetBytes($body)
    $head = "HTTP/1.1 $status`r`nContent-Type: $type`r`nContent-Length: $($bytes.Length)`r`nCache-Control: no-store`r`nConnection: close`r`n`r`n"
    $hb = [Text.Encoding]::ASCII.GetBytes($head)
    $stream.Write($hb, 0, $hb.Length)
    $stream.Write($bytes, 0, $bytes.Length)
    $stream.Flush()
}

function Do-Sync {
    if (-not $script:sp -or -not $script:sp.IsOpen) {
        return '{"ok":false,"msg":"串口未连接"}'
    }
    $now = Get-Date
    $wd = ([int]$now.DayOfWeek + 6) % 7 + 1
    $packet = [byte[]]@(
        [byte]($now.Year - 2000), [byte]$now.Month, [byte]$now.Day,
        [byte]$wd, [byte]$now.Hour, [byte]$now.Minute, [byte]$now.Second
    )
    try {
        $ff = [byte[]]@(0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF)
        $script:sp.Write($ff, 0, 7)
        Start-Sleep -Milliseconds 120
        $script:sp.Write($packet, 0, 7)
    }
    catch {
        return '{"ok":false,"msg":"写入串口失败"}'
    }
    $sent = $now.ToString("yyyy-MM-dd HH:mm:ss")
    return '{"ok":true,"sent":"' + $sent + '"}'
}

# ------------------------------ 启动 ------------------------------

$listener = New-Object System.Net.Sockets.TcpListener([System.Net.IPAddress]::Any, $Web)
$listener.Start()

Write-Host "==============================================="
Write-Host " 实验四上位机已启动"
Write-Host " 网页端口 : $Web"
Write-Host " 本机访问 : http://127.0.0.1:$Web/"
Write-Host " 手机访问 : http://<本机IP>:$Web/   (IP 用 ipconfig 查)"
Write-Host " 串口     : $Port"
Write-Host " 关闭本窗口即停止服务"
Write-Host "==============================================="

$sp = $null
$nextTry = Get-Date
$buf = ""

while ($true) {
    try {
        if (-not $sp -or -not $sp.IsOpen) {
            if ((Get-Date) -gt $nextTry) {
                try {
                    $sp = New-Object System.IO.Ports.SerialPort($Port, 115200, "None", 8, "One")
                    $sp.ReadTimeout = 500
                    $sp.Open()
                    $state.connected = $true
                    $script:nextSync = (Get-Date).AddSeconds(1)
                    Write-Host "[$(Get-Date -Format HH:mm:ss)] 串口 $Port 已打开"
                }
                catch {
                    $sp = $null
                    $state.connected = $false
                    $nextTry = (Get-Date).AddSeconds(2)
                    if ($script:warned -ne $Port) {
                        Write-Host "[$(Get-Date -Format HH:mm:ss)] 串口 $Port 打不开（被占用或不存在），每 2 秒重试"
                        $script:warned = $Port
                    }
                }
            }
        }
        else {
            try {
                if ($sp.BytesToRead -gt 0) {
                    $buf += $sp.ReadExisting()
                    while ($buf.IndexOf("`n") -ge 0) {
                        $i = $buf.IndexOf("`n")
                        $line = $buf.Substring(0, $i).Trim()
                        $buf = $buf.Substring($i + 1)
                        if ($line.Length -gt 0) { Handle-Line $line }
                    }
                    if ($buf.Length -gt 512) { $buf = "" }
                }
            }
            catch {
                $state.connected = $false
                try { $sp.Close() } catch { }
                $sp = $null
                $nextTry = (Get-Date).AddSeconds(2)
                Write-Host "[$(Get-Date -Format HH:mm:ss)] 串口断开，等待重连"
            }
        }

        # 自动校时：串口就绪后对齐一次电脑时间，之后每 5 分钟校准一次，
        # 保证板子始终跟着电脑的系统时间走（加 -NoAutoSync 可关闭）
        if (-not $NoAutoSync -and $state.connected -and $script:nextSync -and ((Get-Date) -gt $script:nextSync)) {
            $syncResult = Do-Sync
            $script:nextSync = (Get-Date).AddSeconds(60)
            if ($syncResult -like '*"ok":true*') {
                Write-Host "[$(Get-Date -Format HH:mm:ss)] 已自动校时"
            }
        }

        if ($listener.Pending()) {
            $client = $listener.AcceptTcpClient()
            try {
                $stream = $client.GetStream()
                $stream.ReadTimeout = 2000

                $reader = New-Object System.IO.StreamReader($stream, [Text.Encoding]::ASCII)
                $requestLine = $reader.ReadLine()
                while ($true) {
                    $h = $reader.ReadLine()
                    if ($null -eq $h -or $h -eq "") { break }
                }

                if ($requestLine) {
                    $parts = $requestLine.Split(' ')
                    $method = $parts[0]
                    $path = $parts[1]
                    if ($path.Contains("?")) { $path = $path.Split('?')[0] }

                    switch -Regex ($method + " " + $path) {
                        "^GET /$"            { if ($state.connected) { $script:nextSync = Get-Date }; Send-Response $stream "200 OK" "text/html; charset=utf-8" $page }
                        "^GET /index.html$"  { if ($state.connected) { $script:nextSync = Get-Date }; Send-Response $stream "200 OK" "text/html; charset=utf-8" $page }
                        "^GET /api/data$"    { Send-Response $stream "200 OK" "application/json; charset=utf-8" (Get-DataJson) }
                        "^POST /api/sync$"   { Send-Response $stream "202 Accepted" "application/json; charset=utf-8" (Do-Sync) }
                        default              { Send-Response $stream "404 Not Found" "text/plain; charset=utf-8" "404" }
                    }
                }
            }
            catch { }
            finally {
                try { $client.Close() } catch { }
            }
        }
    }
    catch {
        Write-Host "[$(Get-Date -Format HH:mm:ss)] 主循环异常：$($_.Exception.Message)"
    }

    Start-Sleep -Milliseconds 20
}
