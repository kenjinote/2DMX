// MotoCross.cpp - Win32 + Box2D + Direct2D 横スクロール・モトクロス最小サンプル
// Build: /DUNICODE /D_UNICODE  /EHsc
// Link:  d2d1.lib dwrite.lib そして Box2D ライブラリ（ランタイム設定をプロジェクトと一致させる）
//
// 操作: ↑アクセル, ↓ブレーキ, A前上げ, D後上げ, Spaceブースト, Rリスタート, Esc終了

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <d2d1.h>
#include <dwrite.h>
#include <wrl/client.h>
#include <vector>
#include <string>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <algorithm>

// ===== Box2D =====
#include <box2d/box2d.h>

#pragma comment(lib, "d2d1.lib")
#pragma comment(lib, "dwrite.lib")

#ifdef _DEBUG
#pragma comment(lib, "debug/box2d.lib")
#else
#pragma comment(lib, "box2d.lib")
#endif

using Microsoft::WRL::ComPtr;

// ---------------- Config ----------------
static const float PIXELS_PER_METER = 60.0f;     // 物理→画面スケール
static const float DT_FIXED = 1.0f / 60.0f;      // 固定ステップ
static const int   VEL_ITERS = 8;
static const int   POS_ITERS = 3;

static const float CHASSIS_W = 1.6f;  // m
static const float CHASSIS_H = 0.45f;
static const float WHEEL_R = 0.38f;
static const float MOTOR_MAX_TORQUE = 130.0f; // Nm 相当（Box2D 単位）

static const float AIR_TILT_TORQUE = 90.0f;   // 空中での機体回転トルク
static const float BRAKE_TORQUE = 160.0f;

static const float BOOST_FORCE = 140.0f; // ブーストの前方力（N 相当）
static const float BOOST_TIME = 2.0f;   // ブースト持続時間（秒）

// コース長（m）
static const float TRACK_LEN_M = 350.0f;

// ---------------- UserData ----------------
enum class BodyTag : uint8_t { None, BikeChassis, Wheel, Pickup, Goal };

struct UserData {
    BodyTag tag{ BodyTag::None };
    int     id{ -1 };     // ピックアップID等
    bool    active{ true };
};

// ---------------- Globals ----------------
HINSTANCE g_hInst = nullptr;
HWND      g_hWnd = nullptr;

ComPtr<ID2D1Factory>          g_d2dFactory;
ComPtr<ID2D1HwndRenderTarget> g_rt;
ComPtr<ID2D1SolidColorBrush>  g_white, g_gray, g_red, g_green, g_yellow, g_cyan;
ComPtr<IDWriteFactory>        g_dwFactory;
ComPtr<IDWriteTextFormat>     g_text;

b2World* g_world = nullptr;

b2Body* g_chassis = nullptr;
b2Body* g_wheelRear = nullptr;
b2Body* g_wheelFront = nullptr;
b2RevoluteJoint* g_motorJoint = nullptr; // 後輪モータ付きジョイント

// 状態
bool g_keyUp = false, g_keyDown = false, g_keyA = false, g_keyD = false, g_keySpace = false;
bool g_raceStarted = false, g_finished = false;
double g_timeStart = 0.0, g_timeNow = 0.0, g_finishTime = 0.0;
float g_boostRemain = 0.0f;

// カメラ
float g_camX = 0.0f; // m
float g_camY = 0.0f; // m

// ピックアップ管理
struct Pickup {
    b2Body* body{ nullptr };
    bool collected{ false };
};
std::vector<Pickup> g_pickups;

// ゴール
b2Body* g_goalSensor = nullptr;

// ハイスピードタイマ
double NowSec() {
    static auto t0 = std::chrono::steady_clock::now();
    auto t = std::chrono::steady_clock::now();
    return std::chrono::duration<double>(t - t0).count();
}

// ---------------- Contact Listener ----------------
struct ContactListener : public b2ContactListener {
    void BeginContact(b2Contact* contact) override {
        auto ua = static_cast<UserData*>(contact->GetFixtureA()->GetBody()->GetUserData().pointer ?
            reinterpret_cast<void*>(contact->GetFixtureA()->GetBody()->GetUserData().pointer) : nullptr);
        auto ub = static_cast<UserData*>(contact->GetFixtureB()->GetBody()->GetUserData().pointer ?
            reinterpret_cast<void*>(contact->GetFixtureB()->GetBody()->GetUserData().pointer) : nullptr);
        auto touch = [&](UserData* u) {
            if (!u) return;
            if (u->tag == BodyTag::Pickup && u->active) {
                // ピックアップ取得
                int id = u->id;
                if (0 <= id && id < (int)g_pickups.size() && !g_pickups[id].collected) {
                    g_pickups[id].collected = true;
                    u->active = false;
                    // ブースト付与（残量を上乗せ）
                    g_boostRemain += BOOST_TIME;
                }
            }
            else if (u->tag == BodyTag::Goal) {
                if (!g_finished && g_raceStarted) {
                    g_finished = true;
                    g_finishTime = g_timeNow - g_timeStart;
                }
            }
            };
        touch(ua); touch(ub);
    }
} g_contactListener;

// ---------------- Rendering helpers ----------------
inline D2D1_POINT_2F W2S(float wx, float wy) {
    float sx = (wx - g_camX) * PIXELS_PER_METER + 0.5f * (float)std::max(1L, (LONG)SendMessage(g_hWnd, WM_GETDPISCALEDSIZE, 0, 0));
    // 上の WM_GETDPISCALEDSIZE は未使用ダミー（位置だけでOK）。実幅は RenderTarget の Size から取る
    D2D1_SIZE_F sz = g_rt->GetSize();
    sx = (wx - g_camX) * PIXELS_PER_METER + 0.5f * sz.width;
    float sy = (g_camY - wy) * PIXELS_PER_METER + 0.5f * sz.height;
    return D2D1::Point2F(sx, sy);
}

void DrawCircle(b2Vec2 c, float r, ID2D1Brush* br, float thick = 2.0f) {
    auto p = W2S(c.x, c.y);
    g_rt->DrawEllipse(D2D1::Ellipse(p, r * PIXELS_PER_METER, r * PIXELS_PER_METER), br, thick);
}
void FillCircle(b2Vec2 c, float r, ID2D1Brush* br) {
    auto p = W2S(c.x, c.y);
    g_rt->FillEllipse(D2D1::Ellipse(p, r * PIXELS_PER_METER, r * PIXELS_PER_METER), br);
}

void DrawPoly(const std::vector<b2Vec2>& v, ID2D1Brush* br, float thick = 2.0f) {
    for (size_t i = 0; i < v.size(); ++i) {
        auto a = v[i], b = v[(i + 1) % v.size()];
        auto pa = W2S(a.x, a.y), pb = W2S(b.x, b.y);
        g_rt->DrawLine(pa, pb, br, thick);
    }
}

void DrawEdge(b2Vec2 a, b2Vec2 b, ID2D1Brush* br, float thick = 2.0f) {
    g_rt->DrawLine(W2S(a.x, a.y), W2S(b.x, b.y), br, thick);
}

void DrawBody(b2Body* body) {
    for (auto f = body->GetFixtureList(); f; f = f->GetNext()) {
        auto type = f->GetType();
        if (type == b2Shape::e_polygon) {
            auto poly = (b2PolygonShape*)f->GetShape();
            std::vector<b2Vec2> pts(poly->m_count);
            for (int i = 0; i < poly->m_count; ++i) {
                pts[i] = body->GetWorldPoint(poly->m_vertices[i]);
            }
            DrawPoly(pts, g_white.Get());
        }
        else if (type == b2Shape::e_circle) {
            auto cir = (b2CircleShape*)f->GetShape();
            b2Vec2 c = body->GetWorldPoint(cir->m_p);
            DrawCircle(c, cir->m_radius, g_white.Get());
        }
    }
}

// ---------------- Physics world creation ----------------
void DestroyWorld() {
    if (g_world) {
        delete g_world;
        g_world = nullptr;
    }
    g_pickups.clear();
    g_goalSensor = nullptr;
    g_chassis = g_wheelRear = g_wheelFront = nullptr;
    g_motorJoint = nullptr;
    g_raceStarted = false;
    g_finished = false;
    g_boostRemain = 0.0f;
}

void AddEdge(b2Body* ground, float x1, float y1, float x2, float y2) {
    b2EdgeShape es;
    es.SetTwoSided(b2Vec2(x1, y1), b2Vec2(x2, y2));
    ground->CreateFixture(&es, 0.0f);
}

void CreateTrack(b2World* w, float startX, float startY) {
    // 地面
    b2BodyDef bd;
    b2Body* ground = w->CreateBody(&bd);

    // 起伏のある簡単なコース
    float x = 0.0f;
    float y = 0.0f;
    float step = 4.0f; // m
    for (int i = 0; i < (int)(TRACK_LEN_M / step); ++i) {
        float x2 = x + step;
        // 高さ関数：緩い丘 + ランプ
        float y2 = 0.5f * std::sin((x2) * 0.06f) + 0.2f * std::sin((x2) * 0.22f);
        if (i % 15 == 10) y2 += 1.8f; // たまにジャンプ台
        AddEdge(ground, x, y, x2, y2);
        x = x2; y = y2;
    }

    // スタート～序盤のフラット
    AddEdge(ground, -8.0f, 0.0f, 0.0f, 0.0f);

    // ゴールセンサー（縦のポールにセンサー）
    {
        b2BodyDef gd;
        gd.position.Set(TRACK_LEN_M, y);
        g_goalSensor = w->CreateBody(&gd);
        b2PolygonShape ps;
        ps.SetAsBox(0.2f, 4.0f, b2Vec2(0, 2.0f), 0.0f);
        b2FixtureDef fd;
        fd.shape = &ps;
        fd.isSensor = true;
        auto ud = new UserData{ BodyTag::Goal, -1, true };
        g_goalSensor->GetUserData().pointer = (uintptr_t)ud;
        g_goalSensor->CreateFixture(&fd);
    }

    // ピックアップ（ブースト）を数個
    for (int i = 0; i < 10; i++) {
        float px = 30.0f + i * 28.0f;
        float py = 1.8f + 0.6f * std::sin(px * 0.21f) + ((i % 2) ? 0.6f : 0.0f);
        b2BodyDef bd;
        bd.type = b2_dynamicBody;
        bd.position.Set(px, py);
        b2Body* p = w->CreateBody(&bd);
        b2CircleShape cs; cs.m_radius = 0.25f;
        b2FixtureDef fd; fd.shape = &cs; fd.isSensor = true;
        auto ud = new UserData{ BodyTag::Pickup, (int)g_pickups.size(), true };
        p->GetUserData().pointer = (uintptr_t)ud;
        p->CreateFixture(&fd);
        g_pickups.push_back({ p,false });
    }
}

void CreateBike(b2World* w, float sx, float sy) {
    // シャーシ
    b2BodyDef bd;
    bd.type = b2_dynamicBody;
    bd.position.Set(sx, sy);
    bd.angularDamping = 0.4f;
    g_chassis = w->CreateBody(&bd);
    {
        b2PolygonShape ps;
        ps.SetAsBox(CHASSIS_W * 0.5f, CHASSIS_H * 0.5f);
        b2FixtureDef fd; fd.shape = &ps; fd.density = 1.5f; fd.friction = 0.7f;
        g_chassis->CreateFixture(&fd);
    }
    {
        auto ud = new UserData{ BodyTag::BikeChassis, -1, true };
        g_chassis->GetUserData().pointer = (uintptr_t)ud;
    }

    // 車輪
    auto makeWheel = [&](float offx)->b2Body* {
        b2BodyDef bd; bd.type = b2_dynamicBody;
        bd.position = g_chassis->GetPosition() + b2Vec2(offx, -0.55f);
        b2Body* wbody = w->CreateBody(&bd);
        b2CircleShape cs; cs.m_radius = WHEEL_R;
        b2FixtureDef fd; fd.shape = &cs; fd.density = 1.0f; fd.friction = 1.6f; // グリップ強め
        wbody->CreateFixture(&fd);
        auto ud = new UserData{ BodyTag::Wheel, -1, true };
        wbody->GetUserData().pointer = (uintptr_t)ud;
        return wbody;
        };

    g_wheelRear = makeWheel(-0.55f);
    g_wheelFront = makeWheel(+0.55f);

    // ジョイント：回転軸（後輪はモータ駆動）
    {
        b2RevoluteJointDef jd;
        jd.Initialize(g_chassis, g_wheelRear, g_wheelRear->GetPosition());
        jd.collideConnected = false;
        jd.enableMotor = true;
        jd.maxMotorTorque = MOTOR_MAX_TORQUE;
        g_motorJoint = (b2RevoluteJoint*)w->CreateJoint(&jd);
    }
    {
        b2RevoluteJointDef jd;
        jd.Initialize(g_chassis, g_wheelFront, g_wheelFront->GetPosition());
        jd.collideConnected = false;
        jd.enableMotor = false;
        w->CreateJoint(&jd);
    }
}

void BuildWorld() {
    DestroyWorld();
    g_world = new b2World(b2Vec2(0.0f, -9.8f));
    g_world->SetContactListener(&g_contactListener);

    CreateTrack(g_world, 0.0f, 0.0f);
    CreateBike(g_world, -4.0f, 1.5f);

    g_timeStart = g_timeNow = NowSec();
    g_raceStarted = false;
    g_finished = false;
    g_boostRemain = 0.0f;
}

// ---------------- Rendering ----------------
void EnsureRT() {
    if (g_rt) return;
    RECT rc; GetClientRect(g_hWnd, &rc);
    D2D1_SIZE_U sz = D2D1::SizeU(rc.right - rc.left, rc.bottom - rc.top);
    g_d2dFactory->CreateHwndRenderTarget(
        D2D1::RenderTargetProperties(),
        D2D1::HwndRenderTargetProperties(g_hWnd, sz),
        &g_rt);
    g_rt->CreateSolidColorBrush(D2D1::ColorF(0xFFFFFF), &g_white);
    g_rt->CreateSolidColorBrush(D2D1::ColorF(0xCCCCCC), &g_gray);
    g_rt->CreateSolidColorBrush(D2D1::ColorF(0xFF4444), &g_red);
    g_rt->CreateSolidColorBrush(D2D1::ColorF(0x44FF44), &g_green);
    g_rt->CreateSolidColorBrush(D2D1::ColorF(0xFFFF66), &g_yellow);
    g_rt->CreateSolidColorBrush(D2D1::ColorF(0x66FFFF), &g_cyan);
}

void DiscardRT() {
    g_white.Reset(); g_gray.Reset(); g_red.Reset(); g_green.Reset(); g_yellow.Reset(); g_cyan.Reset();
    g_rt.Reset();
}

void DrawHUD() {
    if (!g_text) return;
    wchar_t buf[256];
    double t = (g_raceStarted && !g_finished) ? (g_timeNow - g_timeStart)
        : (g_finished ? g_finishTime : 0.0);
    swprintf_s(buf, L"Time: %.2f s   Boost: %.1f s   %s",
        t, (double)g_boostRemain, g_finished ? L"FINISH!" : (g_raceStarted ? L"GO!" : L"Ready"));
    D2D1_SIZE_F sz = g_rt->GetSize();
    D2D1_RECT_F rc = D2D1::RectF(10, 10, sz.width - 10, 60);
    g_rt->DrawTextW(buf, (UINT32)wcslen(buf), g_text.Get(), rc, g_yellow.Get());
}

void Render() {
    EnsureRT();
    g_rt->BeginDraw();
    g_rt->Clear(D2D1::ColorF(0x20242A));

    // カメラ追従
    b2Vec2 cpos = g_chassis->GetPosition();
    g_camX = std::clamp(cpos.x, 0.0f, TRACK_LEN_M);
    g_camY = cpos.y + 1.2f;

    // 地面（グリッド）
    {
        D2D1_SIZE_F sz = g_rt->GetSize();
        float w = sz.width, h = sz.height;
        // 目安グリッド
        for (int i = -10; i <= 10; i++) {
            b2Vec2 a(g_camX + i * 2.0f, g_camY - 6.0f);
            b2Vec2 b(g_camX + i * 2.0f, g_camY + 6.0f);
            DrawEdge(a, b, g_gray.Get(), 0.5f);
        }
        for (int j = -6; j <= 6; j++) {
            b2Vec2 a(g_camX - 10.0f, g_camY + j * 2.0f);
            b2Vec2 b(g_camX + 10.0f, g_camY + j * 2.0f);
            DrawEdge(a, b, g_gray.Get(), 0.5f);
        }
    }

    // 物体描画（簡易：車体・車輪）
    DrawBody(g_chassis);
    DrawBody(g_wheelRear);
    DrawBody(g_wheelFront);

    // ピックアップ描画
    for (size_t i = 0; i < g_pickups.size(); ++i) {
        if (!g_pickups[i].collected) {
            auto p = g_pickups[i].body->GetPosition();
            FillCircle(p, 0.25f, g_cyan.Get());
        }
    }

    // ゴールポール
    if (g_goalSensor) {
        auto pos = g_goalSensor->GetPosition();
        DrawEdge(pos + b2Vec2(0, -0.0f), pos + b2Vec2(0, 4.0f), g_green.Get(), 4.0f);
    }

    DrawHUD();

    g_rt->EndDraw();
}

// ---------------- Update / Control ----------------
void StepPhysics(float dt) {
    // 入力から力を適用
    bool grounded = false;
    // 接地判定：簡易に後輪の接触力を見る
    for (b2ContactEdge* ce = g_wheelRear->GetContactList(); ce; ce = ce->next) {
        if (ce->contact->IsTouching()) { grounded = true; break; }
    }

    // アクセル・ブレーキ（後輪モータ）
    float motorSpeed = 0.0f;
    float torque = 0.0f;
    if (g_keyUp) {
        // 正回転（前進）
        motorSpeed = -60.0f; // Box2Dは反時計回りが正。車軸で前進に合わせるため符号調整
        g_motorJoint->EnableMotor(true);
        g_motorJoint->SetMotorSpeed(motorSpeed);
        g_motorJoint->SetMaxMotorTorque(MOTOR_MAX_TORQUE);
        g_raceStarted = true;
    }
    else if (g_keyDown) {
        g_motorJoint->EnableMotor(true);
        g_motorJoint->SetMotorSpeed(+60.0f); // ブレーキ的に逆回転を強くかける
        g_motorJoint->SetMaxMotorTorque(BRAKE_TORQUE);
        g_raceStarted = true;
    }
    else {
        // 慣性走行
        g_motorJoint->EnableMotor(false);
    }

    // 空中姿勢制御（または弱めに地上でも）
    if (g_keyA) {
        g_chassis->ApplyTorque(+AIR_TILT_TORQUE, true); // 前輪を上げる＝反時計回り
    }
    if (g_keyD) {
        g_chassis->ApplyTorque(-AIR_TILT_TORQUE, true); // 後輪を上げる＝時計回り
    }

    // ブースト（保持中は自動で前方へ押す）。Space で即発動ではなく、拾得すると自動的に残量カウントダウン
    if (g_boostRemain > 0.0f) {
        b2Vec2 dir = g_chassis->GetWorldVector(b2Vec2(1, 0)); // 車体のX軸方向
        g_chassis->ApplyForceToCenter(BOOST_FORCE * dir, true);
        g_boostRemain = std::max(0.0f, g_boostRemain - dt);
    }
    else if (g_keySpace) {
        // 予備：将来「ストック制」にするならここで起動でもOK（今回は常時消費）
    }

    // 物理ステップ
    g_world->Step(DT_FIXED, VEL_ITERS, POS_ITERS);

    // 落下でリスタート
    if (g_chassis->GetPosition().y < -20.0f) {
        BuildWorld();
    }
}

// ---------------- Win32 ----------------
LRESULT CALLBACK WndProc(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
    case WM_SIZE:
        if (g_rt) {
            g_rt->Resize(D2D1::SizeU(LOWORD(lParam), HIWORD(lParam)));
        }
        return 0;
    case WM_KEYDOWN:
    case WM_SYSKEYDOWN:
        if (wParam == VK_ESCAPE) PostQuitMessage(0);
        if (wParam == 'R') { BuildWorld(); }
        if (wParam == VK_UP) g_keyUp = true;
        if (wParam == VK_DOWN) g_keyDown = true;
        if (wParam == 'A') g_keyA = true;
        if (wParam == 'D') g_keyD = true;
        if (wParam == VK_SPACE) g_keySpace = true;
        return 0;
    case WM_KEYUP:
    case WM_SYSKEYUP:
        if (wParam == VK_UP) g_keyUp = false;
        if (wParam == VK_DOWN) g_keyDown = false;
        if (wParam == 'A') g_keyA = false;
        if (wParam == 'D') g_keyD = false;
        if (wParam == VK_SPACE) g_keySpace = false;
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0); return 0;
    }
    return DefWindowProc(hWnd, msg, wParam, lParam);
}

int APIENTRY wWinMain(HINSTANCE hInstance, HINSTANCE, LPWSTR, int nCmdShow) {
    g_hInst = hInstance;

    // D2D/DWrite
    D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED, g_d2dFactory.GetAddressOf());
    DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED, __uuidof(IDWriteFactory), (IUnknown**)g_dwFactory.GetAddressOf());
    g_dwFactory->CreateTextFormat(L"Segoe UI", nullptr, DWRITE_FONT_WEIGHT_BOLD,
        DWRITE_FONT_STYLE_NORMAL, DWRITE_FONT_STRETCH_NORMAL, 18.0f, L"", &g_text);

    // Window
    const wchar_t* kCls = L"MotoCrossWnd";
    WNDCLASSEX wc{ sizeof(WNDCLASSEX) };
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = kCls;
    RegisterClassEx(&wc);

    g_hWnd = CreateWindowEx(0, kCls, L"MotoCross 2D - Win32 + Box2D",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, 1280, 720,
        nullptr, nullptr, hInstance, nullptr);
    ShowWindow(g_hWnd, nCmdShow);
    UpdateWindow(g_hWnd);

    BuildWorld();

    // メインループ（固定タイムステップ + 可変レンダ）
    LARGE_INTEGER freq; QueryPerformanceFrequency(&freq);
    LARGE_INTEGER prev; QueryPerformanceCounter(&prev);
    double acc = 0.0;

    MSG msg{};
    while (true) {
        while (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) { DestroyWorld(); DiscardRT(); return 0; }
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }

        LARGE_INTEGER cur; QueryPerformanceCounter(&cur);
        double dt = double(cur.QuadPart - prev.QuadPart) / double(freq.QuadPart);
        prev = cur;
        acc += dt;
        g_timeNow = NowSec();

        // 固定 60fps で物理を進める
        while (acc >= DT_FIXED) {
            StepPhysics((float)DT_FIXED);
            acc -= DT_FIXED;
        }

        Render();
        // タイトルバーに進行状況
        wchar_t cap[256];
        double t = (g_raceStarted && !g_finished) ? (g_timeNow - g_timeStart)
            : (g_finished ? g_finishTime : 0.0);
        swprintf_s(cap, L"MotoCross 2D  |  x=%.1fm  y=%.1fm  time=%.2fs%s",
            g_chassis->GetPosition().x, g_chassis->GetPosition().y,
            t, g_finished ? L" (FINISH)" : L"");
        SetWindowTextW(g_hWnd, cap);
    }
}
