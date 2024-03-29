#ifndef TEXTURE_EXPORTER
#define TEXTURE_EXPORTER

#define cimg_display 0 // Disable CImg display
#include "./external/CImg.h"
#include <point3.h>
#include <point2.h>
#include <box2.h>
#include <mesh_functions.h>
#include <polyline2.h>
#include <connectivity.h>
#include <UV_param.h>
#include <triangle2.h>

using namespace cimg_library;

template <class ScalarType>
class TxtExporter
{

    static bool FindLabelPos(const std::vector<Geo::Point2<ScalarType>> &VertPos2D,
                             const std::vector<std::vector<int>> &Connectivity,
                             Geo::Point2<ScalarType> &LabelPos)
    {
        std::vector<Geo::Point3<ScalarType>> VertPos3D;
        for (size_t i = 0; i < VertPos2D.size(); i++)
            VertPos3D.push_back(Geo::Point3<ScalarType>(VertPos2D[i].X, VertPos2D[i].Y, 0));

        std::vector<Geo::Point2<ScalarType>> VertUV;
        Geo::UVParam<ScalarType>::TutteEmbedding(VertPos3D, Connectivity, VertUV);

        // then check which edge is close to (0,0)
        ScalarType alpha, beta, gamma;
        int IndexInside = -1;
        for (size_t i = 0; i < Connectivity.size(); i++)
        {
            assert(Connectivity[i].size() == 3);
            int IndexV0 = Connectivity[i][0];
            int IndexV1 = Connectivity[i][1];
            int IndexV2 = Connectivity[i][2];
            Geo::Point2<ScalarType> TP0 = VertUV[IndexV0];
            Geo::Point2<ScalarType> TP1 = VertUV[IndexV1];
            Geo::Point2<ScalarType> TP2 = VertUV[IndexV2];
            Geo::Traingle2<ScalarType> T(TP0, TP1, TP2);
            Geo::Point2<ScalarType> Test_pos(0, 0);

            if (!Geo::IsInside(T, Test_pos))
                continue;
            IndexInside = i;
            Geo::BarycentricCoords(T, Test_pos, alpha, beta, gamma);
            break;
        }
        if (IndexInside == -1)
            return false;

        int IndexV0 = Connectivity[IndexInside][0];
        int IndexV1 = Connectivity[IndexInside][1];
        int IndexV2 = Connectivity[IndexInside][2];
        Geo::Point2<ScalarType> TP0 = VertPos2D[IndexV0];
        Geo::Point2<ScalarType> TP1 = VertPos2D[IndexV1];
        Geo::Point2<ScalarType> TP2 = VertPos2D[IndexV2];
        LabelPos = TP0 * alpha + TP1 * beta + TP2 * gamma;
        return true;
    }

    static void FindImageSize(const std::vector<Geo::Point2<ScalarType>> &VertPos2D,
                              const std::vector<std::vector<int>> &Connectivity,
                              const int maxSize, int &DimX, int &DimY)
    {
        DimX = maxSize;
        DimY = maxSize;
        // Geo::Box2<ScalarType> UVBox;
        // UVBox.Init(VertPos2D);

        // get the maximum size
        // ScalarType MaxBBSize=std::max(UVBox.DimX(),UVBox.DimY());
        // DimX = -1;
        // DimY = -1;
        // if (UVBox.DimX() > UVBox.DimY())
        // {
        //     DimX = maxSize;
        //     DimY = floor(0.5 + (ScalarType)maxSize * (UVBox.DimY() / UVBox.DimX()));
        // }
        // if (UVBox.DimY() > UVBox.DimX())
        // {
        //     DimY = maxSize;
        //     DimX = floor(0.5 + (ScalarType)maxSize * (UVBox.DimX() / UVBox.DimY()));
        // }
    }

    static void FindScaleMin(const std::vector<Geo::Point2<ScalarType>> &VertPos2D,
                             const int &DimX, const int &DimY,
                             Geo::Point2<ScalarType> &minVal,
                             ScalarType &ScaleVal)
    {
        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPos2D);

        Geo::Point2<ScalarType> DiagImg = Geo::Point2<ScalarType>(DimX, DimY);
        ScalarType DiagVal = DiagImg.Norm();
        ScalarType DiagBox = UVBox.Diag();
        minVal = UVBox.Min;
        ScaleVal = DiagVal / DiagBox;
    }

    static void DilateBlack(CImg<unsigned char> &image)
    {
        CImg<unsigned char> mod_img = image;
        for (size_t x = 0; x < image.width(); x++)
            for (size_t y = 0; y < image.height(); y++)
            {
                bool found = false;
                for (int dx = -1; dx <= 1; dx++)
                    for (int dy = -1; dy <= 1; dy++)
                    {
                        int kx = x + dx;
                        int ky = y + dy;
                        if (kx < 0)
                            continue;
                        if (ky < 0)
                            continue;
                        if (kx >= image.width())
                            continue;
                        if (ky >= image.height())
                            continue;
                        found |= (image(kx, ky, 0) == (unsigned char)0);
                        found |= (image(kx, ky, 1) == (unsigned char)0);
                        found |= (image(kx, ky, 2) == (unsigned char)0);
                    }
                if (found)
                {
                    mod_img(x, y, 0) = (unsigned char)0;
                    mod_img(x, y, 1) = (unsigned char)0;
                    mod_img(x, y, 2) = (unsigned char)0;
                }
            }
        image = mod_img;
    }

public:
    static void SaveTxt(const std::vector<Geo::Point2<ScalarType>> &Pos2D,
                        const std::vector<std::vector<int>> &Connectivity,
                        const char *path, int maxSize = 1024, int lineW = 3)
    {
        std::vector<Geo::Point2<ScalarType>> UVpos = Pos2D;
        Geo::UVUtils<ScalarType>::Mirror(UVpos, 1);

        int DimX, DimY;
        FindImageSize(UVpos, Connectivity, maxSize, DimX, DimY);

        // Create a new image (DimX X DimY, 3 channels, white background)
        CImg<unsigned char> image(DimX, DimY, 1, 3, 255);

        Geo::Point2<ScalarType> minVal;
        ScalarType ScaleVal;
        FindScaleMin(UVpos, DimX, DimY, minVal, ScaleVal);

        std::vector<std::vector<Geo::Point2<ScalarType>>> SubMeshesV;
        std::vector<std::vector<std::vector<int>>> SubMeshesF;
        std::vector<std::vector<int>> OriginalV, OriginalF;
        SplitByFFConnectedComponenent<ScalarType>(UVpos, Connectivity,
                                                  SubMeshesV, SubMeshesF,
                                                  OriginalV, OriginalF);

        std::vector<Geo::Point2<ScalarType>> LabelPos;
        std::vector<std::string> Label;

        for (size_t i = 0; i < SubMeshesV.size(); i++)
        {
            Geo::Point2<ScalarType> CurrLabelPos(0, 0);
            bool found = FindLabelPos(SubMeshesV[i], SubMeshesF[i], CurrLabelPos);
            CurrLabelPos -= minVal;
            CurrLabelPos = CurrLabelPos * ScaleVal;
            LabelPos.push_back(CurrLabelPos);
            Label.push_back(std::to_string(i));
        }

        const unsigned char color[] = {0, 0, 0};            // Black color
        const unsigned char background[] = {255, 255, 255}; // White background
        const float opacity = 1.0f;                         // Text opacity (0-1)
        const float angle = 0.0f;                           // Text rotation angle
        const int FontSize = 20;                            // Font size

        std::vector<std::vector<int>> BorderVIdx;
        getBorderSequncesVert(Connectivity, BorderVIdx);

        if (lineW > 0)
        {
            for (size_t i = 0; i < BorderVIdx.size(); i++)
            {
                int sizeB = BorderVIdx[i].size();
                for (size_t j = 0; j < BorderVIdx[i].size(); j++)
                {
                    int IndexV0 = BorderVIdx[i][j];
                    int IndexV1 = BorderVIdx[i][(j + 1) % sizeB];
                    Geo::Point2<ScalarType> P0 = UVpos[IndexV0];
                    Geo::Point2<ScalarType> P1 = UVpos[IndexV1];
                    P0 -= minVal;
                    P0 = P0 * ScaleVal;
                    P1 -= minVal;
                    P1 = P1 * ScaleVal;
                    Geo::Point2<int> P0i(floor(P0.X + 0.5), floor(P0.Y + 0.5));
                    Geo::Point2<int> P1i(floor(P1.X + 0.5), floor(P1.Y + 0.5));
                    image.draw_line(P0i.X, P0i.Y, P1i.X, P1i.Y, color);
                }
            }
            for (size_t s = 0; s < lineW - 1; s++)
                DilateBlack(image);
        }

        for (size_t i = 0; i < LabelPos.size(); i++)
        {
            // const int x = 50, y = 50;                         // Text position
            int x = floor(0.5 + LabelPos[i].X);
            int y = floor(0.5 + LabelPos[i].Y);
            int lenghtX = Label[i].length();
            x -= FontSize / 2 * lenghtX;
            y -= FontSize / 2;
            image.draw_text(x, y, Label[i].c_str(), color, background, opacity, FontSize, angle);
        }

        image.save_bmp(path);
    }

    static void NormalizeUV(std::vector<Geo::Point2<ScalarType>> &VertPos2D)
    {
        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPos2D);
        ScalarType MaxD = std::max(UVBox.DimX(), UVBox.DimY());
        for (size_t i = 0; i < VertPos2D.size(); i++)
        {
            VertPos2D[i] -= UVBox.Min;
            VertPos2D[i] = VertPos2D[i] / MaxD;
        }
    }
};

#endif
