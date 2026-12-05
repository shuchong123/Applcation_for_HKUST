#include <opencv2/opencv.hpp>
#include <fstream>
#include <vector>
#include <string>

using namespace cv;
using namespace std;
using namespace cv::dnn;

// Constants.
const float INPUT_WIDTH = 320.0;      // 修改为你的模型输入宽度
const float INPUT_HEIGHT = 320.0;     // 修改为你的模型输入高度
const float SCORE_THRESHOLD = 0.4;
const float NMS_THRESHOLD = 0.4;
const float CONFIDENCE_THRESHOLD = 0.2;

// Text parameters.
const float FONT_SCALE = 0.7;
const int FONT_FACE = FONT_HERSHEY_SIMPLEX;
const int THICKNESS = 1;

// Colors.
Scalar BLACK = Scalar(0, 0, 0);
Scalar BLUE = Scalar(255, 178, 50);
Scalar YELLOW = Scalar(0, 255, 255);
Scalar RED = Scalar(0, 0, 255);

// Structs.
struct OutputSeg {
    int id;             // 结果类别id
    float confidence;   // 结果置信度
    cv::Rect box;       // 矩形框
    cv::Mat boxMask;    // 矩形框内mask，节省内存空间和加快速度
};

struct MaskParams {
    int netWidth = INPUT_WIDTH;  // 修改为你的模型输入宽度
    int netHeight = INPUT_HEIGHT; // 修改为你的模型输入高度
    float maskThreshold = 0.5;
    cv::Size srcImgShape;
    cv::Vec4d params;
};

// Function declarations.
void LetterBox(const cv::Mat& image, cv::Mat& outImage, cv::Vec4d& params, const cv::Size& newShape,
    bool autoShape = false, bool scaleFill = false, bool scaleUp = true, int stride = 32, const cv::Scalar& color = cv::Scalar(114, 114, 114));

void GetMask2(const Mat& maskProposals, const Mat& maskProtos, OutputSeg& output, const MaskParams& maskParams);

bool Detect(Mat& srcImg, Net& net, vector<OutputSeg>& output);

void DrawPred(Mat& img, vector<OutputSeg> result, vector<string> class_list, vector<Scalar> color);

int main(int argc, char** argv);

// Function implementations.
void LetterBox(const cv::Mat& image, cv::Mat& outImage, cv::Vec4d& params, const cv::Size& newShape,
    bool autoShape, bool scaleFill, bool scaleUp, int stride, const cv::Scalar& color) {
    cv::Size shape = image.size();
    float r = std::min((float)newShape.height / (float)shape.height,
        (float)newShape.width / (float)shape.width);
    if (!scaleUp)
        r = std::min(r, 1.0f);

    float ratio[2]{ r, r };
    int new_un_pad[2] = { (int)std::round((float)shape.width * r),(int)std::round((float)shape.height * r) };

    auto dw = (float)(newShape.width - new_un_pad[0]);
    auto dh = (float)(newShape.height - new_un_pad[1]);

    if (autoShape) {
        dw = (float)((int)dw % stride);
        dh = (float)((int)dh % stride);
    }
    else if (scaleFill) {
        dw = 0.0f;
        dh = 0.0f;
        new_un_pad[0] = newShape.width;
        new_un_pad[1] = newShape.height;
        ratio[0] = (float)newShape.width / (float)shape.width;
        ratio[1] = (float)newShape.height / (float)shape.height;
    }

    dw /= 2.0f;
    dh /= 2.0f;

    if (shape.width != new_un_pad[0] && shape.height != new_un_pad[1]) {
        cv::resize(image, outImage, cv::Size(new_un_pad[0], new_un_pad[1]));
    }
    else {
        outImage = image.clone();
    }

    int top = int(std::round(dh - 0.1f));
    int bottom = int(std::round(dh + 0.1f));
    int left = int(std::round(dw - 0.1f));
    int right = int(std::round(dw + 0.1f));
    params[0] = ratio[0];
    params[1] = ratio[1];
    params[2] = left;
    params[3] = top;
    cv::copyMakeBorder(outImage, outImage, top, bottom, left, right, cv::BORDER_CONSTANT, color);
}

void GetMask2(const Mat& maskProposals, const Mat& maskProtos, OutputSeg& output, const MaskParams& maskParams) {
    int net_width = maskParams.netWidth;
    int net_height = maskParams.netHeight;
    int seg_channels = maskProtos.size[1];
    int seg_height = maskProtos.size[2];
    int seg_width = maskProtos.size[3];
    float mask_threshold = maskParams.maskThreshold;
    Vec4f params = maskParams.params;
    Size src_img_shape = maskParams.srcImgShape;

    Rect temp_rect = output.box;
    int rang_x = floor((temp_rect.x * params[0] + params[2]) / net_width * seg_width);
    int rang_y = floor((temp_rect.y * params[1] + params[3]) / net_height * seg_height);
    int rang_w = ceil(((temp_rect.x + temp_rect.width) * params[0] + params[2]) / net_width * seg_width) - rang_x;
    int rang_h = ceil(((temp_rect.y + temp_rect.height) * params[1] + params[3]) / net_height * seg_height) - rang_y;

    rang_x = max(rang_x, 0);
    rang_y = max(rang_y, 0);
    rang_w = max(rang_w, 1);
    rang_h = max(rang_h, 1);

    if (rang_x + rang_w > seg_width) {
        rang_w = seg_width - rang_x;
    }

    if (rang_y + rang_h > seg_height) {
        rang_h = seg_height - rang_y;
    }

    if (rang_w <= 0 || rang_h <= 0) {
        return;
    }

    vector<Range> roi_rangs;
    roi_rangs.push_back(Range(0, 1));
    roi_rangs.push_back(Range::all());
    roi_rangs.push_back(Range(rang_y, rang_h + rang_y));
    roi_rangs.push_back(Range(rang_x, rang_w + rang_x));

    Mat temp_mask_protos = maskProtos(roi_rangs).clone();
    Mat protos = temp_mask_protos.reshape(0, { seg_channels, rang_w * rang_h });
    Mat matmul_res = (maskProposals * protos).t();
    Mat masks_feature = matmul_res.reshape(1, { rang_h, rang_w });
    Mat dest, mask;

    cv::exp(-masks_feature, dest);
    dest = 1.0 / (1.0 + dest);

    int left = floor((net_width / seg_width * rang_x - params[2]) / params[0]);
    int top = floor((net_height / seg_height * rang_y - params[3]) / params[1]);
    int width = ceil(net_width / seg_width * rang_w / params[0]);
    int height = ceil(net_height / seg_height * rang_h / params[1]);

    resize(dest, mask, Size(width, height), INTER_NEAREST);
    Rect mask_rect = temp_rect - Point(left, top);
    mask_rect &= Rect(0, 0, width, height);
    mask = mask(mask_rect) > mask_threshold;
    if (mask.rows != temp_rect.height || mask.cols != temp_rect.width) {
        resize(mask, mask, temp_rect.size(), INTER_NEAREST);
    }
    output.boxMask = mask;
}

bool Detect(Mat& srcImg, Net& net, vector<OutputSeg>& output) {
    Mat blob;
    output.clear();
    int col = srcImg.cols;
    int row = srcImg.rows;
    Mat netInputImg;
    Vec4d params;
    LetterBox(srcImg, netInputImg, params, cv::Size(INPUT_WIDTH, INPUT_HEIGHT));
    blobFromImage(netInputImg, blob, 1 / 255.0, cv::Size(INPUT_WIDTH, INPUT_HEIGHT), cv::Scalar(0, 0, 0), true, false);
    net.setInput(blob);
    std::vector<cv::Mat> net_output_img;
    vector<string> output_layer_names{ "output0","output1" };
    net.forward(net_output_img, output_layer_names);

    std::vector<int> class_ids;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;
    std::vector<vector<float>> picked_proposals;
    int net_width = net_output_img[0].size[2];
    int net_height = net_output_img[0].size[1];
    int score_length = net_width - 37;
    float* pdata = (float*)net_output_img[0].data;
    for (int r = 0; r < net_height; r++) {
        float box_score = pdata[4];
        if (box_score >= CONFIDENCE_THRESHOLD) {
            cv::Mat scores(1, score_length, CV_32FC1, pdata + 5);
            Point classIdPoint;
            double max_class_socre;
            minMaxLoc(scores, 0, &max_class_socre, 0, &classIdPoint);
            max_class_socre = (float)max_class_socre;
            if (max_class_socre >= SCORE_THRESHOLD) {
                vector<float> temp_proto(pdata + 5 + score_length, pdata + net_width);
                picked_proposals.push_back(temp_proto);
                float x = (pdata[0] - params[2]) / params[0];
                float y = (pdata[1] - params[3]) / params[1];
                float w = pdata[2] / params[0];
                float h = pdata[3] / params[1];
                int left = MAX(int(x - 0.5 * w + 0.5), 0);
                int top = MAX(int(y - 0.5 * h + 0.5), 0);
                int width = MIN(int(w + 0.5), srcImg.cols - left);
                int height = MIN(int(h + 0.5), srcImg.rows - top);

                if (width > 0 && height > 0) {
                    class_ids.push_back(classIdPoint.x);
                    confidences.push_back(max_class_socre * box_score);
                    boxes.push_back(Rect(left, top, width, height));
                }
            }
        }
        pdata += net_width;
    }

    vector<int> indices;
    NMSBoxes(boxes, confidences, SCORE_THRESHOLD, NMS_THRESHOLD, indices);
    MaskParams maskParams;
    maskParams.netWidth = INPUT_WIDTH;
    maskParams.netHeight = INPUT_HEIGHT;
    maskParams.maskThreshold = 0.5;
    maskParams.srcImgShape = srcImg.size();
    maskParams.params = params;

    for (int i = 0; i < indices.size(); i++) {
        int idx = indices[i];
        OutputSeg result;
        result.id = class_ids[idx];
        result.confidence = confidences[idx];
        result.box = boxes[idx];
        Mat mask_proposals = Mat(picked_proposals[idx]).t();
        GetMask2(mask_proposals, net_output_img[1], result, maskParams);
        output.push_back(result);
    }
    return true;
}

void DrawPred(Mat& img, vector<OutputSeg> result, vector<string> class_list, vector<Scalar> color) {
    Mat mask = img.clone();
    for (int i = 0; i < result.size(); i++) {
        int left, top;
        left = result[i].box.x;
        top = result[i].box.y;

        Rect rect = result[i].box;
        rect.x = max(0, rect.x);
        rect.y = max(0, rect.y);
        rect.width = min(rect.width, img.cols - rect.x);
        rect.height = min(rect.height, img.rows - rect.y);

        rectangle(img, result[i].box, color[result[i].id], 2, 8);

        if (result[i].boxMask.rows && result[i].boxMask.cols > 0) {
            mask(result[i].box).setTo(color[result[i].id], result[i].boxMask);
        }

        string label = class_list[result[i].id] + ":" + to_string(result[i].confidence);
        int baseLine;
        Size labelSize = getTextSize(label, FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseLine);
        top = max(top, labelSize.height);
        putText(img, label, Point(left, top), FONT_HERSHEY_SIMPLEX, 1, color[result[i].id], 2);
    }
    addWeighted(img, 0.5, mask, 0.5, 0, img);
    imshow("Instance Segmentation", img);
    waitKey(0);
}

int main(int argc, char** argv) {
    string image_path = "/home/fangyehao/jxb1.jpg";
    string onnx_model_path = "/home/fangyehao/yolo_C++_segmentation_02/jixiebi-seg-320.onnx";
    string coco_names_path = "/home/fangyehao/yolo_C++_segmentation_02/jixiebi.names";

    Mat image = imread(image_path);
    if (image.empty()) {
        cout << "Could not open or find the image!" << endl;
        return -1;
    }

    Net net = readNet(onnx_model_path);
    if (net.empty()) {
        cout << "Could not load the ONNX model!" << endl;
        return -1;
    }

    vector<string> class_list;
    ifstream ifs(coco_names_path);
    string line;
    while (getline(ifs, line)) {
        class_list.push_back(line);
    }

    vector<Scalar> color;
    srand(time(0));
    for (int i = 0; i < class_list.size(); i++) {
        int b = rand() % 256;
        int g = rand() % 256;
        int r = rand() % 256;
        color.push_back(Scalar(b, g, r));
    }

    vector<OutputSeg> output;
    double start = getTickCount();
    Detect(image, net, output);
    double end = getTickCount();
    double inference_time = (end - start) / getTickFrequency() * 1000;

    string label = format("Inference time : %.2f ms", inference_time);
    putText(image, label, Point(20, 40), FONT_FACE, FONT_SCALE, RED);
    DrawPred(image, output, class_list, color);

    return 0;
}
