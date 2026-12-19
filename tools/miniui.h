// A panel of labels, buttons, sliders and rows, drawn with Direct2D and DirectWrite, which are part of Windows.
// Immediate mode: call the widgets every frame, top to bottom; a widget says in its return value what the
// mouse did to it. Nothing here knows about models or Direct3D.
#pragma once

#include <d2d1.h>
#include <dwrite.h>
#include <wrl/client.h>

#include <algorithm>
#include <string>

#pragma comment(lib, "d2d1.lib")
#pragma comment(lib, "dwrite.lib")

struct MiniUI {
    // What the mouse did since the last frame, in pixels of the panel. Filled in by the window.
    struct Input {
        float x = -1, y = -1, wheel = 0;
        bool down = false;
    } input;

    static constexpr float kRow = 22, kGap = 4, kPad = 10;
    static D2D1_COLOR_F Rgb(unsigned rgb, float a = 1) { return {float(rgb >> 16 & 255) / 255, float(rgb >> 8 & 255) / 255, float(rgb & 255) / 255, a}; }
    static constexpr unsigned kBack = 0x1F2228, kText = 0xD8DCE3, kDim = 0x8A919E, kWidget = 0x343A45, kHot = 0x465063, kOn = 0x3D74C9, kWarn = 0xE7A64A, kBad = 0xF07070;

    bool Init()
    {
        if (FAILED(D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED, factory.GetAddressOf()))) return false;
        if (FAILED(DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED, __uuidof(IDWriteFactory), reinterpret_cast<IUnknown**>(dwrite.GetAddressOf())))) return false;
        const auto format = [&](float size, DWRITE_FONT_WEIGHT weight, Microsoft::WRL::ComPtr<IDWriteTextFormat>& out) {
            if (FAILED(dwrite->CreateTextFormat(L"Segoe UI", nullptr, weight, DWRITE_FONT_STYLE_NORMAL, DWRITE_FONT_STRETCH_NORMAL, size, L"", &out))) return false;
            out->SetParagraphAlignment(DWRITE_PARAGRAPH_ALIGNMENT_CENTER);
            return true;
        };
        return format(13, DWRITE_FONT_WEIGHT_NORMAL, text_) && format(13, DWRITE_FONT_WEIGHT_SEMI_BOLD, bold_);
    }

    // Between Begin and End the widgets may be called. `target` may be a window or a bitmap.
    void Begin(ID2D1RenderTarget* target, float width, float height)
    {
        if (target != target_) {
            target_ = target;
            brush_.Reset();
            target->CreateSolidColorBrush(Rgb(kText), &brush_);
        }
        width_ = width;
        height_ = height;
        pressed_ = input.down && !wasDown_;
        if (!input.down) held_ = 0;
        const bool inside = input.x >= 0 && input.x < width && input.y >= 0 && input.y < height;
        if (inside) scroll_ -= input.wheel * 3 * (kRow + kGap);
        scroll_ = std::clamp(scroll_, 0.0f, std::max(0.0f, content_ - height));
        y_ = kPad - scroll_;
        column_ = 0;
        columns_ = 1;
        id_ = 0;
        target->BeginDraw();
        target->Clear(Rgb(kBack));
    }

    HRESULT End() // D2DERR_RECREATE_TARGET: make the target again and carry on
    {
        content_ = y_ + scroll_ + kPad;
        if (content_ > height_) { // how far down the panel is, as a thin bar on the right
            const float h = height_ * height_ / content_, top = scroll_ / content_ * height_;
            Fill({width_ - 4, top, width_ - 1, top + h}, kHot);
        }
        wasDown_ = input.down;
        input.wheel = 0;
        return target_->EndDraw();
    }

    void Columns(int n) { columns_ = std::max(1, n), column_ = 0; } // the next n widgets share one row
    void Space(float pixels = 8) { y_ += pixels; }

    void Heading(const std::wstring& s)
    {
        Space(6);
        const D2D1_RECT_F r = Next(kRow);
        Draw(s, r, kText, bold_.Get());
        Fill({r.left, r.bottom - 1, r.right, r.bottom}, kWidget);
    }

    // One line, cut off at the edge of the panel. `right` is put at the right end, dimmer.
    void Label(const std::wstring& s, unsigned color = kText, const std::wstring& right = {})
    {
        const D2D1_RECT_F r = Next(kRow - 4);
        Draw(s, r, color);
        if (!right.empty()) Draw(right, r, kDim, text_.Get(), DWRITE_TEXT_ALIGNMENT_TRAILING);
    }

    // As many lines as the text needs.
    void Paragraph(const std::wstring& s, unsigned color = kText)
    {
        Microsoft::WRL::ComPtr<IDWriteTextLayout> layout;
        if (FAILED(dwrite->CreateTextLayout(s.c_str(), UINT32(s.size()), text_.Get(), width_ - 2 * kPad, 1000, &layout))) return;
        layout->SetParagraphAlignment(DWRITE_PARAGRAPH_ALIGNMENT_NEAR);
        DWRITE_TEXT_METRICS m{};
        layout->GetMetrics(&m);
        const D2D1_RECT_F r = Next(m.height);
        if (!Visible(r)) return;
        brush_->SetColor(Rgb(color));
        target_->DrawTextLayout({r.left, r.top}, layout.Get(), brush_.Get());
    }

    // True in the frame the button is clicked. `on` draws it as the chosen one of a group.
    bool Button(const std::wstring& s, bool on = false)
    {
        const D2D1_RECT_F r = Next(kRow);
        const int id = ++id_;
        const bool hot = Over(r);
        if (hot && pressed_) held_ = id;
        Fill(r, on ? kOn : hot ? kHot : kWidget, 3);
        Draw(s, r, kText, text_.Get(), DWRITE_TEXT_ALIGNMENT_CENTER);
        return hot && pressed_;
    }

    // A row of a list: as a button, but flat and with its text on the left.
    bool Row(const std::wstring& s, bool on, const std::wstring& right = {}, unsigned color = kText)
    {
        const D2D1_RECT_F r = Next(kRow - 2, 1);
        ++id_;
        const bool hot = Over(r);
        if (on || hot) Fill(r, on ? kOn : kWidget, 2);
        const D2D1_RECT_F inner{r.left + 6, r.top, r.right - 6, r.bottom};
        Draw(s, inner, color);
        if (!right.empty()) Draw(right, inner, on ? kText : kDim, text_.Get(), DWRITE_TEXT_ALIGNMENT_TRAILING);
        return hot && pressed_;
    }

    // True while the value is being dragged.
    bool Slider(const std::wstring& s, float& value, float lo, float hi)
    {
        const D2D1_RECT_F r = Next(kRow);
        const int id = ++id_;
        if (Over(r) && pressed_) held_ = id;
        const bool dragging = held_ == id;
        if (dragging && hi > lo) value = lo + (hi - lo) * std::clamp((input.x - r.left) / (r.right - r.left), 0.0f, 1.0f);
        const float t = hi > lo ? std::clamp((value - lo) / (hi - lo), 0.0f, 1.0f) : 0;
        Fill(r, kWidget, 3);
        Fill({r.left, r.top, r.left + (r.right - r.left) * t, r.bottom}, dragging ? kOn : kHot, 3);
        Draw(s, {r.left + 6, r.top, r.right - 6, r.bottom}, kText);
        return dragging;
    }

    Microsoft::WRL::ComPtr<ID2D1Factory> factory;
    Microsoft::WRL::ComPtr<IDWriteFactory> dwrite;

private:
    D2D1_RECT_F Next(float height, float gap = kGap)
    {
        const float w = (width_ - 2 * kPad - kGap * float(columns_ - 1)) / float(columns_), x = kPad + float(column_) * (w + kGap);
        const D2D1_RECT_F r{x, y_, x + w, y_ + height};
        if (++column_ >= columns_) {
            column_ = 0;
            columns_ = 1;
            y_ += height + gap;
        }
        return r;
    }
    bool Visible(const D2D1_RECT_F& r) const { return r.bottom > 0 && r.top < height_; }
    bool Over(const D2D1_RECT_F& r) const { return input.x >= r.left && input.x < r.right && input.y >= r.top && input.y < r.bottom && input.y < height_; }
    void Fill(const D2D1_RECT_F& r, unsigned color, float radius = 0)
    {
        if (!Visible(r)) return;
        brush_->SetColor(Rgb(color));
        if (radius > 0) target_->FillRoundedRectangle({r, radius, radius}, brush_.Get());
        else target_->FillRectangle(r, brush_.Get());
    }
    void Draw(const std::wstring& s, const D2D1_RECT_F& r, unsigned color, IDWriteTextFormat* format = nullptr, DWRITE_TEXT_ALIGNMENT align = DWRITE_TEXT_ALIGNMENT_LEADING)
    {
        if (!Visible(r) || s.empty()) return;
        if (!format) format = text_.Get();
        format->SetTextAlignment(align);
        format->SetWordWrapping(DWRITE_WORD_WRAPPING_NO_WRAP);
        brush_->SetColor(Rgb(color));
        target_->DrawText(s.c_str(), UINT32(s.size()), format, r, brush_.Get(), D2D1_DRAW_TEXT_OPTIONS_CLIP);
        format->SetWordWrapping(DWRITE_WORD_WRAPPING_WRAP);
    }

    Microsoft::WRL::ComPtr<IDWriteTextFormat> text_, bold_;
    Microsoft::WRL::ComPtr<ID2D1SolidColorBrush> brush_;
    ID2D1RenderTarget* target_ = nullptr;
    float width_ = 0, height_ = 0, y_ = 0, scroll_ = 0, content_ = 0;
    int column_ = 0, columns_ = 1, id_ = 0, held_ = 0;
    bool wasDown_ = false, pressed_ = false;
};
