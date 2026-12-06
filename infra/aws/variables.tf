variable "aws_region" {
  description = "AWS region for SkyCrew ECS Fargate + ALB deployment."
  type        = string
  default     = "ap-south-1"
}

variable "name_prefix" {
  description = "Resource name prefix matching skycrew* IAM policy scope."
  type        = string
  default     = "skycrew"
}

variable "skycrew_image_tag" {
  description = "Tag for the skycrew FastAPI container image in ECR."
  type        = string
  default     = "latest"
}

variable "px4_image_tag" {
  description = "Tag for the mirrored px4io/px4-sitl image in ECR."
  type        = string
  default     = "v1.18.0"
}

variable "task_cpu" {
  description = "Fargate task CPU units (1024 = 1 vCPU)."
  type        = number
  default     = 1024
}

variable "task_memory" {
  description = "Fargate task memory in MiB."
  type        = number
  default     = 2048
}

variable "desired_count" {
  description = "Desired number of Fargate tasks (set to 1 once ECR images + secret values exist)."
  type        = number
  default     = 1
}
